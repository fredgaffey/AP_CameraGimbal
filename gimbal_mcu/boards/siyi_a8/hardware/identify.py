#!/usr/bin/env python3
"""Finds a motor's resistance, torque constant, friction, cogging and inertia without touching its wires.

This file is the one place for the procedure: the steps, the stop rules and the sums. It moves nothing.
A machine does, and has three things:

    machine.run(step)   does one Step and returns a Record
    machine.off()       motors off
    machine.meter       Meter: what the supply's display or logger can show

identify_sim.py is a simulated machine. The bench machine belongs to the experiment runner, gimbal_mcu/rig.

    identify.py --units 200               how well it works on random simulated units
    identify.py --units 200 --resolution 0.01
"""
import argparse
import json
from dataclasses import dataclass, field

import numpy as np

from hardware import load

AXES = ("roll", "pitch", "yaw")
ASSUMED_RAIL_V = 9.0        # the firmware's voltage scale
PAIRS = 4                   # electrical turns per joint turn. The count falls as the vector turns forward
MAX_V = 2.0
STOCK_COUNTS_PER_A = 0.25 * 4096 / 3.3   # stock's (V - 1.65) * 4000, if that is in mA
REVERSED = ("the motor pulls away from where the vector points: reversed motor, wrong encoder zero or wrong phase order")


class Stop(Exception):
    """The test must not go on. The motors are off."""


@dataclass
class Meter:
    resolution_a: float = 0.001
    rate_hz: float = 4.0


@dataclass
class Step:
    """kind  lock  a vector that stands still in space, at angle_deg (electrical) from where the rotor is now
             hold  the joint loop holds the joint, and volts are added along the rotor's field
             turn  the joint loop turns the joint by angle_deg and back at speed_rads
             push  plus and minus volts of torque in turn, each for a tenth of the time, loop off"""
    kind: str
    seconds: float
    volts: float = 0.0
    angle_deg: float = 0.0
    speed_rads: float = 0.0
    weight_nm: float = 0.0  # torque at level of a known weight that a person has stuck on


@dataclass
class Record:
    count: np.ndarray       # 1 kHz, 4096 a turn, unwrapped from the start of the run
    q_v: np.ndarray         # 1 kHz, demand that makes torque
    d_v: np.ndarray         # 1 kHz, demand along the field. Both on the 9 V scale
    current: np.ndarray     # 500 Hz x 9, raw readings
    angle_deg: np.ndarray   # 500 Hz, electrical angle of the vector's d axis in space
    supply_a: np.ndarray    # at the meter's rate, rounded as it shows them
    supply_v: float = 12.0


@dataclass
class Result:
    axis: str
    values: dict = field(default_factory=dict)      # name: (value, one standard error, unit)
    channels: dict = field(default_factory=dict)    # phase: (channel, counts per ampere)
    notes: list = field(default_factory=list)


def joint_deg(count):
    return count * 360 / 4096


def check_direction(machine, out):
    """A slow vector must lead the rotor: same way, same place. Small steps, so that no stop is reached."""
    path = (0, 40, 80, 40, 0, -40, -80, -40, 0)
    for volts in (1.0, MAX_V):
        zero = machine.run(Step("hold", 2.0))
        seen, load_a, reading = [], [], []
        for angle in path:
            r = machine.run(Step("lock", 1.2, volts, angle))
            moved = joint_deg(r.count[-200:].mean() - zero.count.mean())
            if abs(moved) > 30:
                raise Stop(REVERSED)
            seen.append(-moved * PAIRS)
            load_a.append(r.supply_a[len(r.supply_a) // 3:].mean())
            reading.append(r.current.mean(0) - zero.current.mean(0))
        seen, want = np.array(seen), np.array(path, float)
        slope = np.polyfit(want, seen, 1)[0]
        if slope < -0.3:
            raise Stop("the motor turns the wrong way: wrong phase order or encoder direction")
        # From above and from below, friction pulls the rotor to either side of the vector.
        away = seen.mean() - want.mean()
        if np.ptp(seen) > 40 and (abs(away) > 35 or slope > 1.5):
            raise Stop(REVERSED)
        if slope > 0.6:
            out.values["zero_error_deg"] = (away, 5.0, "electrical deg")
            return
    flows = np.abs(reading).max() > 6 * 12 / np.sqrt(600) + 2
    rise = np.mean(load_a) - zero.supply_a.mean()
    if not flows and rise < 0.008:
        raise Stop("no movement and no current: the motor is disconnected")
    raise Stop(f"current flows but the joint does not follow {MAX_V} V: jammed joint, open phase or very weak motor")


LEVELS = (2.0, -2.0, 1.5, -2.0, 2.0, -1.5)


def resistance(machine, rail_v, rail_error, out, rounds=4, efficiency=(0.88, 0.035)):
    """Zero, level, zero, level ... at several joint angles, all phases together."""
    records, where = [], []
    for k in range(rounds):
        angle = (0, 30, 60, -30)[k % 4]      # electrical: 0 to 15 deg of the joint
        for v in LEVELS:
            records += [machine.run(Step("hold", 2.0, 0.0, angle)), machine.run(Step("hold", 2.0, v, angle))]
            where += [k, k]
        records.append(machine.run(Step("hold", 2.0, 0.0, angle)))
        where.append(k)
    scale = rail_v / ASSUMED_RAIL_V
    watts = np.array([r.supply_a[int(0.3 * len(r.supply_a)):].mean() * r.supply_v for r in records])
    square = np.array([1.5 * scale**2 * np.mean(r.q_v**2 + r.d_v**2) for r in records])
    on = [i for i in range(1, len(records) - 1) if records[i].d_v.mean() != 0]
    rise = np.array([watts[i] - (watts[i - 1] + watts[i + 1]) / 2 for i in on])
    x = np.array([square[i] - (square[i - 1] + square[i + 1]) / 2 for i in on])
    if rise.max() / records[0].supply_v > 0.3:
        raise Stop("far more current than the smallest resistance allows: short circuit")
    slope = (x @ rise) / (x @ x)
    left = rise - slope * x
    scatter = 1.3 * np.sqrt(left @ left / (len(x) - 1) / (x @ x))      # neighbours share a zero
    # A display that always rounds the same way does not average out.
    rounding = machine.meter.resolution_a * records[0].supply_v / np.sqrt(12) / np.abs(x).mean() / 2
    error = np.hypot(scatter, rounding)
    eta, eta_error = efficiency
    good = slope > 3 * error
    if good:
        r = 1 / (eta * slope) / 1.015        # the copper is some 4 K warmer than before the test
        out.values["resistance_supply"] = (r, r * np.sqrt((error / slope) ** 2 + (eta_error / eta) ** 2 + (2 * rail_error / rail_v) ** 2 + 0.015**2), "ohm")
        groups = np.array([where[i] for i in on])
        each = np.array([(x[groups == g] @ rise[groups == g]) / (x[groups == g] @ x[groups == g]) for g in range(rounds)])
        if np.ptp(each) > 0.7 * slope and np.ptp(each) > 6 * error * np.sqrt(rounds):
            raise Stop("the power depends on the angle: one phase is open")
    counts = channels(records, on, scale, out)
    combine(out, counts, good)
    return records


def phase_volts(r, scale):
    """Volts of phases A, B, C against the star point, per current sample."""
    d, q = (np.interp(np.arange(len(r.angle_deg)), np.arange(len(v)) / 2, v) for v in (r.d_v, r.q_v))
    a = np.radians(r.angle_deg[:, None] - np.array([0, 120, 240]))
    return scale * (d[:, None] * np.cos(a) - q[:, None] * np.sin(a))


def channels(records, on, scale, out):
    """Which of the nine readings follows which phase, and by how many counts per volt."""
    means = np.array([r.current.mean(0) for r in records])
    volts = np.array([phase_volts(r, scale).mean(0) for r in records])
    def rise(a):
        return np.array([a[i] - (a[i - 1] + a[i + 1]) / 2 for i in on])
    y, x = rise(means), rise(volts)
    found = {}
    for k in range(3):
        slope = (x[:, k] @ y) / (x[:, k] @ x[:, k])
        left = y - x[:, k:k + 1] * slope
        error = np.sqrt((left**2).sum(0) / (len(on) - 1) / (x[:, k] @ x[:, k]))
        share = 1 - (left**2).sum(0) / np.maximum((y**2).sum(0), 1e-9)
        best = int(np.argmax(share))
        if share[best] > 0.95 and abs(slope[best]) > 8 * error[best]:
            found["ABC"[k]] = (best, slope[best], error[best], (means[:, best] - slope[best] * volts[:, k]).mean())
    if len({c for c, *_ in found.values()}) == 3:
        out.channels = found
        return found
    out.notes.append("the MCU's current readings do not follow the phases: only the supply was used")
    return None


def combine(out, counts, supply_good):
    """Supply: right on average, coarse. Readings: fine, but their scale is a guess until the two agree."""
    if not counts:
        if not supply_good:
            raise Stop("no current seen by the supply or the MCU: disconnected, or the display is too coarse")
        out.values["resistance"] = out.values["resistance_supply"]
        return
    slope = np.mean([abs(s) for _, s, *_ in counts.values()])
    spread = np.std([abs(s) for _, s, *_ in counts.values()]) / slope
    noise = np.sqrt(np.mean([e**2 for _, _, e, _ in counts.values()]) / 3) / slope
    by_stock = STOCK_COUNTS_PER_A / slope / 1.015
    error = by_stock * np.sqrt(0.05**2 + spread**2 / 3 + noise**2)
    if not supply_good:
        out.notes.append("the supply's display is too coarse. Resistance rests on stock's scale, unchecked")
        out.values["resistance"] = (by_stock, 0.3 * by_stock, "ohm")
        return
    r, e, _ = out.values["resistance_supply"]
    if abs(by_stock - r) < 2.5 * np.hypot(e, error) and e < 0.15 * r:
        w = 1 / e**2, 1 / error**2
        r, e = (w[0] * r + w[1] * by_stock) / sum(w), 1 / np.sqrt(sum(w))
        out.notes.append("stock's current scale agrees with the supply, and both were used")
    else:
        out.notes.append("stock's current scale does not agree with the supply, or cannot be checked. The supply alone was used")
    out.values["resistance"] = (r, e, "ohm")
    out.values["counts_per_a"] = (slope * r, slope * e, "counts/A")


def q_counts(r, out):
    """Torque current in counts, from the three assigned readings."""
    a = np.radians(r.angle_deg)
    mean = np.mean([abs(s) for _, s, *_ in out.channels.values()])
    total = 0
    for k, name in enumerate("ABC"):
        c, s, _, zero = out.channels[name]
        total = total - 2 / 3 * (r.current[:, c] - zero) * (mean / s) * np.sin(a - np.radians(120 * k))
    return total, mean


def turning(machine, rail_v, out, reach, weight_nm, rounds=5):
    """Friction, cogging and back EMF from turns, and torque per volt from a known weight."""
    scale = rail_v / ASSUMED_RAIL_V

    def passes(r):
        """Forward and back: volts over joint angle, without the ends."""
        angle = np.radians(joint_deg(r.count - r.count[0]))
        speed = np.gradient(np.convolve(angle, np.ones(21) / 21, "same"), 0.001)
        steady = np.abs(np.abs(speed) - s) < 0.25 * s
        steady[:30] = steady[-30:] = False
        return angle, speed, steady
    slow, fast = 0.25, 2.2
    s = slow
    r = machine.run(Step("turn", 4 * np.radians(reach) / slow + 1, 0, reach, slow))
    angle, speed, steady = passes(r)
    bins = np.linspace(angle[steady].min(), angle[steady].max(), 25)
    def curve(sign):
        use = steady & (np.sign(speed) == sign)
        place = np.digitize(angle[use], bins)
        return np.array([r.q_v[use][place == b].mean() if (place == b).any() else np.nan for b in range(1, len(bins))]) * scale
    up, down = curve(1), curve(-1)
    friction = np.nanmean(up - down) / 2
    friction_error = np.nanstd(up - down) / 2 / np.sqrt(8) + 0.1 * abs(friction)
    both = (up + down) / 2
    ok = np.isfinite(both)
    middle = (bins[1:] + bins[:-1]) / 2
    cogging = both[ok] - np.polyval(np.polyfit(middle[ok] - middle[ok].mean(), both[ok], 2), middle[ok] - middle[ok].mean())
    noise = np.nanstd(up - down) / 2
    size = np.sqrt(max(0.0, cogging.var() - noise**2 / 2))
    out.values["friction_volts"] = (abs(friction), friction_error, "V")
    out.values["cogging_volts_rms"] = (size, 0.25 * cogging.std() + 0.5 * noise + 0.002, "V")
    # Back EMF: what the volts hold beyond the current. Viscous friction needs current, back EMF does not.
    if out.channels:
        rows, y, group = [], [], []
        for k in range(rounds):
            for s in (fast, slow):
                r = machine.run(Step("turn", 4 * np.radians(reach) / s + 0.3, 0, reach, s))
                n, slope = q_counts(r, out)
                angle = np.radians(joint_deg(r.count - r.count[0]))
                blocks = len(n) // 10                       # of 20 ms
                turn = angle[:blocks * 20].reshape(blocks, 20)
                speed = (turn[:, -2:].mean(1) - turn[:, :2].mean(1)) / 0.018
                volts = scale * r.q_v[:blocks * 20].reshape(blocks, 20).mean(1)
                y += list(volts - n[:blocks * 10].reshape(blocks, 10).mean(1) / slope)
                rows += [[1, x] for x in speed]
                group += [k] * blocks
        rows, y, group = np.array(rows), np.array(y), np.array(group)
        fit = np.linalg.lstsq(rows, y, rcond=None)[0]
        each = [np.linalg.lstsq(rows[group == k], y[group == k], rcond=None)[0][1] for k in range(rounds)]
        error = 1.3 * np.std(each, ddof=1) / np.sqrt(rounds) + 0.001     # V s/rad
        emf = abs(fit[1])
        out.values["back_emf"] = (emf, np.hypot(error, 0.06 * emf), "V s/rad")
        out.values["kt_from_emf"] = (1.5 * emf, 1.5 * np.hypot(error, 0.06 * emf), "N m/A")
    if weight_nm:
        bare, loaded = [], []
        for k in range(3):
            for w, into in ((0, bare), (weight_nm, loaded)):
                s = slow
                r = machine.run(Step("turn", 4 * np.radians(10) / slow + 1, 0, 10, slow, w))
                _, speed, steady = passes(r)
                up, down = steady & (speed > 0), steady & (speed < 0)
                if min(up.sum(), down.sum()) < 100:
                    out.notes.append("the joint does not turn evenly with the weight: no torque per volt from it")
                    return
                into.append(scale * (r.q_v[up].mean() + r.q_v[down].mean()) / 2)
        change = abs(np.mean(loaded) - np.mean(bare))
        error = np.hypot(np.std(bare, ddof=1), np.std(loaded, ddof=1)) / np.sqrt(3) + 0.002
        gain = weight_nm / change
        out.values["torque_per_volt"] = (gain, gain * np.hypot(error / change, 0.05), "N m/V")
        ohm, e, _ = out.values["resistance"]
        out.values["kt_from_weight"] = (gain * ohm, gain * ohm * np.sqrt((error / change) ** 2 + 0.05**2 + (e / ohm) ** 2), "N m/A")
    elif "kt_from_emf" in out.values:
        kt, e, _ = out.values["kt_from_emf"]
        ohm, f, _ = out.values["resistance"]
        out.values["torque_per_volt"] = (kt / ohm, kt / ohm * np.hypot(e / kt, f / ohm), "N m/V")


def inertia(machine, rail_v, out):
    """Equal pushes both ways. Friction and weight drop out of the difference where the joint turns the same way."""
    if "torque_per_volt" not in out.values:
        return
    volts = min(MAX_V, max(1.0, 4 * out.values["friction_volts"][0]))
    gain, gain_error, _ = out.values["torque_per_volt"]
    found = []
    for _ in range(6):
        r = machine.run(Step("push", 0.3, volts))
        angle, t = np.radians(joint_deg(r.count)), np.arange(len(r.count)) / 1000
        speed = np.gradient(np.convolve(np.pad(angle, 5, "edge"), np.ones(11) / 11, "valid"), 0.001)
        way = np.clip(speed / 0.1, -1, 1)
        twice = lambda x: np.cumsum(np.cumsum(x)) * 1e-6
        model = np.stack([np.ones_like(t), t, t * t / 2, twice(r.q_v), twice(way)], 1)
        found.append(np.linalg.lstsq(model, angle, rcond=None)[0][3])
    a, error = abs(np.mean(found)), np.std(found, ddof=1) / np.sqrt(len(found))
    j = gain * rail_v / ASSUMED_RAIL_V / a
    out.values["inertia"] = (j, j * np.sqrt((error / a) ** 2 + (gain_error / gain) ** 2 + 0.05**2), "kg m2")


def warmth(machine, out, seconds=120):
    """Copper as its own thermometer: the same readings before and after heating. Scales drop out."""
    if not out.channels:
        out.notes.append("no winding temperature without the MCU's current readings")
        return
    def conductance():
        total = []
        for v in (2, -2, 2, -2):
            zero, r = machine.run(Step("hold", 0.5, 0)), machine.run(Step("hold", 1.0, v))
            rise = r.current.mean(0) - zero.current.mean(0)
            volts = phase_volts(r, 1).mean(0) - phase_volts(zero, 1).mean(0)
            s = np.array([out.channels[p][1] for p in "ABC"])
            y = np.array([rise[out.channels[p][0]] for p in "ABC"]) / s
            total.append((volts @ y) / (volts @ volts))
        return np.mean(total), np.std(total, ddof=1) / 2
    cold, e0 = conductance()
    machine.run(Step("hold", seconds, MAX_V))
    hot, e1 = conductance()
    share = 0.97          # of the resistance is copper, the rest is the driver
    out.values["winding_warmed"] = ((cold / hot - 1) / 0.00393 / share, np.hypot(e0 / cold, e1 / hot) / 0.00393 + 2.5, "K")


def identify(machine, axis, rail_v=9.0, rail_error=0.25, weight_nm=None):
    """Everything for one motor. Raises Stop, with the motors off, when something is not as it should be."""
    out = Result(axis)
    try:
        check_direction(machine, out)
        resistance(machine, rail_v, rail_error, out)
        turning(machine, rail_v, out, reach=18 if axis == "roll" else 30, weight_nm=weight_nm)
        inertia(machine, rail_v, out)
        warmth(machine, out)
    finally:
        machine.off()
    return out


def readings(results, date):
    """Text for measure.py."""
    lines = [f'date = "{date}"']
    for r in results:
        lines += ["", "[[identified]]", f'axis = "{r.axis}"']
        for name in ("resistance", "kt_from_weight", "kt_from_emf", "winding_warmed"):
            if name in r.values:
                v, e, _ = r.values[name]
                lines += [f"{name} = {v:.5g}", f"{name}_error = {e:.3g}"]
    return "\n".join(lines) + "\n"


def study(units, seed, meter, board="siyi_a8", **options):
    """Error of each value over random units, and how often the truth lies within two standard errors."""
    from identify_sim import Unit
    hw, rows, stops = load(board), {}, {}
    for i in range(units):
        unit = Unit(hw, seed + i, meter, **options)
        weight = 0.0 if unit.axis == "yaw" else 0.00074
        try:
            out = identify(unit, unit.axis, *unit.rail_reading(), weight)
        except Stop as e:
            stops[str(e)] = stops.get(str(e), 0) + 1
            continue
        for name, truth in unit.truth().items():
            if name in out.values:
                v, e, _ = out.values[name]
                rows.setdefault(name, []).append((v - truth, e, truth))
    table = {}
    for name, x in rows.items():
        x = np.array(x)
        relative = name not in ("winding_warmed", "zero_error_deg")
        size = np.abs(x[:, 0]) / (np.abs(x[:, 2]) if relative else 1) * (100 if relative else 1)
        said = x[:, 1] / (np.abs(x[:, 2]) if relative else 1) * (100 if relative else 1)
        table[name] = {"units": len(x), "error_half": round(float(np.median(size)), 2), "error_95": round(float(np.percentile(size, 95)), 2),
                       "said": round(float(np.median(said)), 2), "within_2": round(float((np.abs(x[:, 0]) < 2 * x[:, 1]).mean()), 3),
                       "in": "%" if relative else "K or deg"}
    return {"units": units, "resolution_a": meter.resolution_a, "options": options, "values": table, "stops": stops}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--units", type=int, default=50)
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--resolution", type=float, default=0.001)
    a.add_argument("--rate", type=float, default=4.0)
    a.add_argument("--fault", default="")
    a.add_argument("--readings", default="", help="good, scaled or dead: the MCU's current inputs")
    a.add_argument("--rail-measured", action="store_true")
    a = a.parse_args()
    print(json.dumps(study(a.units, a.seed, Meter(a.resolution, a.rate), fault=a.fault, readings=a.readings, rail_measured=a.rail_measured)))


if __name__ == "__main__":
    main()
