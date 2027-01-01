"""Summarise bench_control output. Usage: bench_report.py FILE... [--against LAW] [--kinds]

Each ratio compares two laws on the same gimbal and the same flight. Below 1 is better than the reference law.
"""
import json
import statistics
import sys

# measure: kinds of flight it is judged on
HOLD = ("hover", "gust", "vibration", "turn", "knock", "sitl_lock", "follow", "sitl_follow")
FOLLOW = ("follow", "sitl_follow")
EVERY = HOLD + ("fast_pan", "slow_pan", "step", "track")
MEASURES = {
    "rms_deg": HOLD, "peak_deg": HOLD, "blur_degs": EVERY, "jerk_degsss": EVERY, "trail_deg": FOLLOW,
    "overshoot_deg": ("fast_pan", "step"), "settle_s": ("fast_pan", "step"), "lag_s": ("track",), "volts_rms": EVERY,
    "heat_v2": EVERY, "sustained_v": EVERY, "hiss_v": EVERY, "ready_s": ("start",),
}


def load(paths):
    runs, refused, seeds = {}, set(), set()
    for path in paths:
        for line in open(path):
            if not line.startswith("{"):
                continue
            row = json.loads(line)
            seeds.add(row["seed"])
            if row.get("refused"):
                refused.add(row["seed"])
            else:
                runs[row["law"], row["seed"], row["kind"]] = row
    return runs, len(seeds), len(refused)


def table(runs, reference, kinds=False):
    laws = list(dict.fromkeys(law for law, *_ in runs))
    lines = []
    for name, where in MEASURES.items():
        for group in ([(k,) for k in where] if kinds else [where]):
            cells = []
            for law in laws:
                pairs = [(row[name], runs[reference, seed, kind][name]) for (l, seed, kind), row in runs.items()
                         if l == law and kind in group]
                values = [a for a, _ in pairs]
                text = f"{law}: {statistics.median(values):.3g} / {max(values):.3g}"
                if law != reference:
                    ratios = sorted(a / b for a, b in pairs if b > 1e-6) or [1.0]
                    text += (f" (x{statistics.median(ratios):.2f}, p95 x{ratios[int(0.95 * len(ratios))]:.2f}, "
                             f"worse {sum(r > 1.02 for r in ratios)}/{len(ratios)})")
                cells.append(text)
            lines.append(f"{name:13s} {group[0] if kinds else '':12s}" + " | ".join(cells))
    for law in laws:
        rows = [(seed, kind, r) for (l, seed, kind), r in runs.items() if l == law and kind != "start"]
        lost = [(seed, kind, round(r["outside_s"], 2), r["faults"]) for seed, kind, r in rows if r["outside_s"] > 0 or r["faults"]]
        lines.append(f"{law}: left STABILISE or faulted in {len(lost)} of {len(rows)} flights {lost[:5]}")
    return lines


if __name__ == "__main__":
    arguments = sys.argv[1:]
    reference = arguments.pop(arguments.index("--against") + 1) if "--against" in arguments else "stock"
    runs, seeds, refused = load([a for a in arguments if not a.startswith("--")])
    print(f"{seeds} gimbals, {refused} refused because stock cannot hold them. Median / worst")
    print("\n".join(table(runs, reference, "--kinds" in arguments)))
