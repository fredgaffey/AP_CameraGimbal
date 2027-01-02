#!/usr/bin/env python3
"""Prints what the gimbal did, in order, from a camera log: a8_log.py 00000012.BIN [--plot out.png]"""
import argparse

from pymavlink import mavutil

STATE = "start checks ready active fault update".split()
SOURCE = "none camera vehicle web diagnostic".split()
MODE = "hold angle rate centre keep-alive".split()
FAULT = ("config time-reversed time-early deadline-missed sample-future sample-reversed sample-stale axis-invalid "
         "non-finite out-of-travel overspeed drive control opposed stalled tracking sensor-mismatch overload "
         "uncalibrated").split()
AXIS = "roll pitch yaw".split()


def name(table, number):
    return table[number] if number < len(table) else str(number)


def describe(m):
    values = f"{m.V1:.3f} {m.V2:.3f} {m.V3:.3f} {m.V4:.3f}"
    bits = m.Bits & 0xFFFFFFFF
    return {
        1: lambda: "gimbal started, " + ("after a reset" if m.Det else "power was switched on"),
        2: lambda: f"crash: {('cause', 'at', 'called from')[min(m.Det, 2)]} {bits:#x}",
        3: lambda: f"{name(STATE, bits)} -> {name(STATE, m.Det)}",
        4: lambda: f"FAULT {name(FAULT, m.Det)}, all: {' '.join(name(FAULT, i) for i in range(32) if bits >> i & 1)}. "
                   f"{m.V1:.1f} V, {m.V2:.0f} degC, {m.V3:.0f} overruns, {m.V4:.0f} sensor timeouts",
        5: lambda: f"  {name(AXIS, m.Ax)}: encoder {bits}, speed {m.V1:.3f} rad/s, target {m.V2:.3f} rad, demand "
                   f"{m.V3:.2f} V, camera angle {m.V4:.3f} rad",
        6: lambda: f"{name(AXIS, m.Ax)} motor {('free again', 'held', 'pushed away')[min(m.Det, 2)]}, speed {m.V1:.3f} rad/s, "
                   f"target {m.V2:.3f} rad, demand {m.V3:.2f} V",
        7: lambda: f"command {name(MODE, m.Det)} from {name(SOURCE, m.Ax)}, axes {bits & 7}, to earth {bits >> 8 & 7}: {values}",
        8: lambda: f"command from {name(SOURCE, m.Ax)} refused, reason {m.Det}: {values}",
        9: lambda: f"control: {name(SOURCE, bits)} -> {name(SOURCE, m.Det)}",
        10: lambda: "motors off until the power is switched off",
        11: lambda: "horizon may be off" if m.Det else "horizon good",
        12: lambda: f"sensor faults {bits:#x}",
        13: lambda: f"motor protection {bits:#x}, {m.V1:.1f} V",
        14: lambda: f"setting {m.Ax} = {m.V1:g}, result {m.Det}",
        15: lambda: f"health {m.Det}, links {bits:#010x}",
        16: lambda: f"stabiliser {bits} -> {m.Det}",
    }.get(m.Code, lambda: f"event {m.Code}")()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log")
    parser.add_argument("--plot", metavar="PNG")
    options = parser.parse_args()
    reader = mavutil.mavlink_connection(options.log)
    wanted = ["GME", "MSG", "GMF", "GMT", "GMS"]
    lines, signals, lost, zero = [], {"GMF": [], "GMT": []}, 0, None
    while (m := reader.recv_match(type=wanted)) is not None:
        zero = m.TimeUS if zero is None else zero
        kind, t = m.get_type(), (m.TimeUS - zero) / 1e6
        if kind in signals:
            if not m.Flg & 2:
                signals[kind].append((t, m))
        elif kind == "MSG":
            lines.append((t, "  message: " + m.Message))
        elif kind == "GME":
            if m.Lost != lost:
                lines.append((t, f"  {m.Lost - lost} events lost"))
                lost = m.Lost
            lines.append((t, describe(m)))
    for t, text in sorted(lines, key=lambda x: x[0]):
        print(f"{t:10.3f}  {text}")
    if options.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        _, axes = plt.subplots(4, 1, sharex=True, figsize=(12, 10))
        for ax, (kind, fields, label) in zip(axes, [("GMF", "GX GY GZ", "gyro deg/s"), ("GMT", "ER EP EY", "encoder deg"),
                                                   ("GMT", "TR TP TY", "target deg"), ("GMT", "VR VP VY", "demand V")]):
            rows = sorted(signals[kind], key=lambda x: x[0])
            for field in fields.split():
                ax.plot([t for t, _ in rows], [getattr(m, field) for _, m in rows], label=field, linewidth=0.7)
            ax.set_ylabel(label)
            ax.legend(loc="upper right")
        axes[-1].set_xlabel("s")
        plt.savefig(options.plot, dpi=110)


if __name__ == "__main__":
    main()
