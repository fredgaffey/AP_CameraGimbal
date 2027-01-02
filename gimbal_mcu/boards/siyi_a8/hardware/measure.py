#!/usr/bin/env python3
"""Puts bench readings into hardware.toml. See readings-example.toml.

Resistance and torque constant (from identify.py), rail and input power replace their values at once. Temperatures do not belong to one value:
the model runs many samples and keeps those that agree with the reading, which narrows several bounds.

    measure.py my-readings.toml [--write]
    measure.py --rank       which reading would narrow the answer most
"""
import argparse
import copy
import re
import sys
import tomllib

import numpy as np

from hardware import load
from network import AXES, ID, Network, junctions

ERROR = {"case": 2.0, "winding": 4.0, "half": 0.15, "base": 3.0}  # K, K, share, K


def put(hw, name, value, error, source):
    e = hw.entries[name]
    if not 0.5 * e["low"] < value < 2 * e["high"]:
        raise SystemExit(f"{name} = {value:.3g} is far outside {e['low']} to {e['high']}. Check the reading and its unit")
    e.update(value=value, low=value - error, high=value + error, kind="measured", source=source, spread="tri")


def direct(hw, r):
    source = f"bench {r['date']}"
    bridge = hw["driver.r_bridge_ohm"]
    for m in r.get("identified", []):    # bridge and wiring are in the reading, and the copper is at 25 degC or so
        put(hw, f"motor.r_{m['axis']}_ohm", m["resistance"] - bridge, 2 * m["resistance_error"], source)
    found = [(m[k], m[k + "_error"]) for m in r.get("identified", []) for k in ("kt_from_weight", "kt_from_emf") if k in m]
    if found:                            # one value for all three motors
        value, error = min(found, key=lambda x: x[1] / x[0])
        put(hw, "motor.kt_nm_per_a", value, 2 * error, source)
    if "rail" in r:
        put(hw, "supply.motor_rail_v", r["rail"]["volts"], 0.05, source)
    if "input" in r:
        watts = r["input"]["volts"] * r["input"]["amps"]
        put(hw, "electronics.total_w", watts * hw["supply.converter_efficiency"] - 3 * hw["driver.idle_w"], 0.12 * watts, source)


def predict(hw, values, held=(), base=None):
    """What each sample would have shown: list of (kind, array)."""
    net, out = Network(hw, values), []
    for h in held:
        i = AXES.index(h["axis"])
        room = float(h["room_c"])
        warm = net.steady([[0, 0, 0]], room)
        for _, t, _ in net.run(warm, [[h["volts"] if k == i else 0 for k in range(3)]], room, [h["seconds"]], first_dt=1.0):
            pass
        j, j0 = junctions(net, t, room), junctions(net, warm, room)
        case, hot, cool = (j[:, ID[f"{p}_{h['axis']}"]] for p in ("bracket", "hot", "cool"))
        copper0 = j0[:, ID[f"hot_{h['axis']}"]] / 3 + j0[:, ID[f"cool_{h['axis']}"]] * 2 / 3
        out += [("case", case), ("winding", hot / 3 + cool * 2 / 3 - copper0)]
        before = j0[:, ID["bracket_" + h["axis"]]]
        half, last, last_t = np.full(net.n, np.nan), case, 0.0
        for now, t, _ in net.run(t, [[0, 0, 0]], room, [2400], first_dt=2.0):
            c = junctions(net, t, room)[:, ID["bracket_" + h["axis"]]]
            level = (case + before) / 2
            new = np.isnan(half) & (c < level)
            half[new] = (last_t + (last - level) / np.maximum(last - c, 1e-9) * (now - last_t))[new]
            last, last_t = c, now
        out.append(("half", np.nan_to_num(half, nan=2400)))
    if base:
        room = float(base["room_c"])
        out.append(("base", junctions(net, net.steady([[0, 0, 0]], room), room)[:, ID["base"]]))
    return out


def weigh(kind, predicted, seen):
    error = np.log(predicted / seen) / ERROR[kind] if kind == "half" else (predicted - seen) / ERROR[kind]
    return -0.5 * error**2


def quantile(x, w, q):
    order = np.argsort(x)
    return np.interp(q, np.cumsum(w[order]) - w[order] / 2, x[order])


def narrow(hw, r, n=4000):
    held = r.get("held", [])
    if not held and "base" not in r:
        return
    values = hw.sample(n, seed=7)
    told = predict(hw, values, held, r.get("base"))
    seen = []
    for h in held:
        seen += [h.get("motor_case_c"), h.get("winding_warmed"), h.get("half_cooled_s")]
    seen += [r["base"]["celsius"]] if "base" in r else []
    log = sum((weigh(k, p, s) for (k, p), s in zip(told, seen) if s is not None), np.zeros(n))
    w = np.exp(log - log.max())
    w /= w.sum()
    enough = 1 / (w**2).sum()
    if log.max() < -4.5 or enough < 40:
        raise SystemExit(f"The readings do not fit the model (only {enough:.0f} samples agree). Check them, or widen bounds. Nothing changed")
    net = Network(hw, values)
    for axis in {h["axis"] for h in held}:
        drive = [[5 if a == axis else 0 for a in AXES]]
        for _, t, _ in net.run(net.steady([[0, 0, 0]], 25.0), drive, 25.0, [174], first_dt=1.0):
            pass
        t = junctions(net, t, 25.0)[:, ID["hot_" + axis]]
        was, now = np.percentile(t, [5, 95]), quantile(t, w, [0.05, 0.95])
        print(f"{axis} winding after 174 s at 5 V, 25 degC air: {was[0]:.0f} to {was[1]:.0f} before these temperatures, {now[0]:.0f} to {now[1]:.0f} degC with them")
    for name, x in values.items():
        e = hw.entries[name]
        if e["kind"] == "measured" or np.ptp(x) == 0:
            continue
        if e["spread"].startswith("choice"):
            best = max(np.unique(x), key=lambda o: w[x == o].sum())
            if w[x == best].sum() > 0.95:
                e.update(value=float(best), low=float(best), high=float(best), spread="fixed", kind="derived", source=e["source"], note=f"Settled by readings of {r['date']}")
            continue
        before = np.percentile(x, 95) - np.percentile(x, 5)
        low, mid, high = quantile(x, w, [0.02, 0.5, 0.98])
        inner = np.diff(quantile(x, w, [0.05, 0.95]))[0]
        if inner < 0.8 * before:
            e.update(low=float(low), value=float(mid), high=float(high), kind="derived", note=f"Narrowed by readings of {r['date']}")


def write(hw, old):
    """Changes only the lines of changed values, so that comments and order stay."""
    text, section, lines = hw.path.read_text(), None, []
    for line in text.splitlines():
        m = re.match(r"\[value\.(\w+)\]", line)
        section = m[1] if m else None if line.startswith("[") else section
        m = re.match(r"(\w+) = \{ value", line)
        name = f"{section}.{m[1]}" if m and section else None
        if name and hw.entries[name] != old[name]:
            fields = ", ".join(f'{k} = {float(f"{v:.4g}") if isinstance(v, (int, float)) else chr(34) + v + chr(34)}' for k, v in hw.entries[name].items())
            line = f"{m[1]} = {{ {fields} }}"
        lines.append(line)
    hw.path.write_text("\n".join(lines) + "\n")


def rank(hw, n=3000, truths=60):
    """Remaining width of the pitch winding temperature after 174 s at 5 V, as a share of today's."""
    values = hw.sample(n, seed=3)
    net = Network(hw, values)
    for _, t, _ in net.run(net.steady([[0, 0, 0]], 25.0), [[0, 0, 5]], 25.0, [174]):
        pass
    answer = junctions(net, t, 25.0)[:, ID["hot_pitch"]]
    told = dict(predict(hw, values, [dict(axis="pitch", volts=2.0, seconds=600, room_c=21)], dict(room_c=21)))
    told2 = dict(predict(hw, values, [dict(axis="pitch", volts=2.0, seconds=120, room_c=21)]))
    r = np.log(values["motor.r_pitch_ohm"])
    power = values["electronics.total_w"]
    arm = values["material.k_arm_w_mk"]
    errors = {
        "resistance by power draw": lambda i: -0.5 * ((r - r[i]) / 0.06) ** 2,
        "case temperature held at 2 V": lambda i: weigh("case", told["case"], told["case"][i]),
        "winding warming at 2 V, by its resistance": lambda i: weigh("winding", told2["winding"], told2["winding"][i]),
        "cooling curve of the case": lambda i: weigh("half", told["half"], told["half"][i]),
        "are the arms metal or plastic": lambda i: np.where(arm == arm[i], 0.0, -50.0),
        "base temperature": lambda i: weigh("base", told["base"], told["base"][i]),
        "input power": lambda i: -0.5 * ((power - power[i]) / 0.25) ** 2,
    }
    full = np.diff(np.percentile(answer, [5, 95]))[0]

    def left(names):
        widths = []
        for i in range(truths):
            log = sum(errors[k](i) for k in names)
            w = np.exp(log - log.max())
            widths.append(np.diff(quantile(answer, w / w.sum(), [0.05, 0.95]))[0] / full)
        return float(np.mean(widths))

    out = {k: left([k]) for k in errors}
    first = "resistance by power draw"
    for k in list(errors)[1:5]:
        out[f"{first} + {k}"] = left([first, k])
    return out


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("readings", nargs="?")
    a.add_argument("--board", default="siyi_a8")
    a.add_argument("--write", action="store_true")
    a.add_argument("--rank", action="store_true")
    a = a.parse_args()
    hw = load(a.board)
    if a.rank:
        for k, x in sorted(rank(hw).items(), key=lambda kv: kv[1]):
            print(f"{100 * x:4.0f} % of the range left: {k}")
        return
    if not a.readings:
        sys.exit("give a readings file")
    with open(a.readings, "rb") as f:
        r = tomllib.load(f)
    old = copy.deepcopy(hw.entries)
    direct(hw, r)
    narrow(hw, r)
    for name, e in hw.entries.items():
        if e != old[name]:
            o = old[name]
            print(f"{name}: {o['value']:.3g} ({o['low']:.3g} to {o['high']:.3g}) -> {e['value']:.3g} ({e['low']:.3g} to {e['high']:.3g}) {e['unit']}, {e['kind']}")
    if a.write:
        write(hw, old)
        load(a.board)


if __name__ == "__main__":
    main()
