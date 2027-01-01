#!/usr/bin/env python3
"""Draws every unknown within its bounds and reports ranges and chances, as JSON.

    sample.py stall --where bench --axis pitch    one motor held still at each voltage
    sample.py steady                              normal flight, imbalance, warm-up
    sample.py merge a.json b.json > results.json

A chance here is a share of samples. It is only as good as the guessed bounds in hardware.toml.
"""
import argparse
import json
import sys

import numpy as np

from hardware import draw, load
from network import AXES, ID, LIMIT, NODES, Network, junctions, limit_of

VOLTS = (0.5, 1.0, 1.5, 1.9, 2.0, 4.5, 5.0)
# our rule in the tree, ours at half of stock (fold, off), stock (fold, off), ten minutes, an hour
TIMES = (5, 10, 57, 87, 114, 174, 600, 3600)
MOTOR = ("hot", "bracket", "bell", "driver")
ELECTRONICS = ("mcu", "video", "sensor", "imu")


def places(where, n, seed):
    """Air temperature, wind in m/s, sun in W/m2."""
    u = np.random.default_rng(seed + 1000).random((3, n))
    if where == "bench":
        return 18 + 12 * u[0], np.zeros(n), np.zeros(n)
    if where == "hot":  # on the ground in the sun before take-off
        return np.full(n, 45.0), np.zeros(n), 800 + 200 * u[2]
    return -10 + 55 * u[0], 2 + 13 * u[1], 1000 * u[2]


def spread(x):
    return [round(float(q), 2) for q in np.percentile(x, (5, 50, 95))]


def ranks(values, y):
    """Rank correlation of every input with y, strongest first."""
    rank = lambda x: np.argsort(np.argsort(x)) - (len(x) - 1) / 2
    ry = rank(y)
    out = {}
    for name, x in values.items():
        if np.ptp(x) > 0:
            rx = rank(x + 1e-9 * np.arange(len(x)) * (np.ptp(x) / len(x)))
            out[name] = round(float(rx @ ry / np.sqrt((rx @ rx) * (ry @ ry))), 2)
    return dict(sorted(out.items(), key=lambda kv: -abs(kv[1]))[:8])


def stall(hw, where, axis, n, seed, volts=VOLTS):
    values = hw.sample(n, seed)
    net = Network(hw, values)
    air, wind, sun = places(where, n, seed)
    kw = dict(wind=wind, sun=sun)
    warm = net.steady([[0, 0, 0]], air, **kw)
    limits = {p: values[f"limit.{LIMIT[p]}_c"] for p in MOTOR}
    out = {}
    for v in volts:
        drive = [[v if a == axis else 0 for a in AXES]]
        last_t, last = 0.0, junctions(net, warm, air)
        when = {p: np.full(n, np.inf) for p in MOTOR}
        rows = {}
        for now, raw, keep in net.run(warm, drive, air, TIMES, **kw):
            t = junctions(net, raw, air)
            for p in MOTOR:
                a, b = last[:, ID[f"{p}_{axis}"]], t[:, ID[f"{p}_{axis}"]]
                new = (b > limits[p]) & np.isinf(when[p])
                part = np.clip((limits[p] - a) / np.where(b > a, b - a, 1), 0, 1)
                when[p][new] = (last_t + part * (now - last_t))[new]
            last_t, last = now, t
            if keep:
                first = np.min([when[p] for p in MOTOR], axis=0)
                rows[str(int(now))] = {
                    "winding_c": spread(t[:, ID["hot_" + axis]]),
                    "magnet_c": spread(t[:, ID["bell_" + axis]]),
                    "bracket_c": spread(t[:, ID["bracket_" + axis]]),
                    "driver_c": spread(t[:, ID["driver_" + axis]]),
                    "imu_shift_k": spread(t[:, ID["imu"]] - junctions(net, warm, air)[:, ID["imu"]]),
                    "over": round(float(np.isfinite(first).mean()), 4),
                    "over_by_part": {p: round(float(np.isfinite(when[p]).mean()), 4) for p in MOTOR},
                }
                if int(now) == 174:
                    drivers_174 = ranks(values, np.max([t[:, ID[f"{p}_{axis}"]] - limits[p] for p in MOTOR], axis=0))
        parts = np.array([when[p] for p in MOTOR])
        hit = np.isfinite(first)
        heat = net.heat(warm, np.array(drive, float), sun, 0) - net.heat(warm, np.zeros((1, 3)), sun, 0)
        out[str(v)] = {
            "motor_w_at_start": spread(heat.sum(axis=1)),
            "at": rows,
            "first_over_s": [None if np.isinf(x) else round(float(x), 1) for x in np.percentile(first, (1, 5, 50), method="lower")],
            "first_part": {p: round(float((parts.argmin(axis=0) == i)[hit].mean()), 2) if hit.any() else 0 for i, p in enumerate(MOTOR)},
            "what_matters": drivers_174,
        }
    return {"where": where, "axis": axis, "samples": n, "volts": out}


def steady(hw, n, seed):
    values = hw.sample(n, seed)
    net = Network(hw, values)
    out = {}
    normal, heavy = values["mechanics.normal_rms_v"], values["mechanics.imbalance_v"]
    zero = np.zeros(n)
    loads = {"motors off": (zero, zero, zero), "normal flight": (normal, normal, normal),
             "hard imbalance on roll and pitch": (normal, heavy, heavy), "all three at 1.9 V": (zero + 1.9,) * 3}
    for where in ("bench", "flight", "hot"):
        air, wind, sun = places(where, n, seed)
        for name, v in loads.items():
            t = junctions(net, net.steady(np.stack(v, axis=1), air, wind=wind, sun=sun), air)
            row = {"motor_over": round(float(np.any([t[:, ID[f"{p}_{a}"]] > values[f"limit.{LIMIT[p]}_c"] for p in MOTOR for a in AXES], axis=0).mean()), 4)}
            for p in ELECTRONICS:
                row[p + "_over"] = round(float((t[:, ID[p]] > values[f"limit.{LIMIT[p]}_c"]).mean()), 4)
            for p in ("hot_yaw", "hot_roll", "hot_pitch", "base", "mcu", "video", "sensor", "imu", "driver_pitch"):
                row[p + "_c"] = spread(t[:, ID[p]])
            out[f"{name}, {where}"] = row
    # Switch on from cold: how far and how fast the IMU warms, and the gyro bias with it.
    air, wind, sun = places("bench", n, seed)
    start = np.repeat(air[:, None], len(NODES), axis=1)
    last_t, last, rate = 0.0, start, zero
    for now, t, _ in net.run(start, np.stack(loads["normal flight"], axis=1), air, (3600,), first_dt=1.0):
        rate = np.maximum(rate, (t - last)[:, ID["imu"]] / (now - last_t))
        last_t, last = now, t
    rise = t[:, ID["imu"]] - air
    out["warm-up on the bench"] = {
        "imu_rise_k": spread(rise), "imu_fastest_k_per_min": spread(60 * rate),
        "gyro_bias_shift_dps": spread(rise * values["imu.gyro_tempco_dps_k"]),
        "gyro_bias_fastest_dps_per_min": spread(60 * rate * values["imu.gyro_tempco_dps_k"]),
        "input_w": spread((values["electronics.total_w"] + 3 * values["driver.idle_w"]) / values["supply.converter_efficiency"]),
    }
    return {"samples": n, "steady": out}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("what", choices=("stall", "steady", "merge"))
    a.add_argument("files", nargs="*")
    a.add_argument("--board", default="siyi_a8")
    a.add_argument("--where", default="bench", choices=("bench", "hot", "flight"))
    a.add_argument("--axis", default="pitch", choices=AXES)
    a.add_argument("--samples", type=int, default=3000)
    a.add_argument("--seed", type=int, default=1)
    a = a.parse_args()
    if a.what == "merge":
        out = {}
        for f in a.files:
            d = json.load(open(f))
            out.update({"steady": d} if "steady" in d else {f"stall {d['where']} {d['axis']}": d})
        json.dump(out, sys.stdout, indent=1, sort_keys=True)
        print()
        return
    hw = load(a.board)
    print(json.dumps(stall(hw, a.where, a.axis, a.samples, a.seed) if a.what == "stall" else steady(hw, a.samples, a.seed)))


if __name__ == "__main__":
    main()
