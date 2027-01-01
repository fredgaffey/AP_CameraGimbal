"""Test what goes beyond stock: each improvement alone, the benchmark against its record, and the cost per tier.

python3 -m gimbal_mcu.tests.run_improvements [--record]
--record replaces tests/data/bench_record.json after a change that is meant to move the numbers.
The record holds a short set (six gimbals, all flights). The full set belongs on a cluster, see docs/motion.md.
"""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import shutil
import statistics
import sys

from gimbal_mcu.tests import bench_report, build
from gimbal_mcu.tests.evidence import run_task
from gimbal_mcu.tests.run_stabiliser import CORE, CHAIN, REPLAY_PYTHON, VOLTAGE

MCU = build.MCU
RECORD = MCU / "tests/data/bench_record.json"
SEEDS = ("1", "8")
LAWS = ("stock", "now", "own:2", "own:4", "own:8", "own:14", "own:14@1000")
# Small differences are noise of the compiler or of a flight that hangs on one sample.
FLOOR = {"rms_deg": 0.05, "peak_deg": 0.2, "blur_degs": 0.3, "jerk_degsss": 500, "trail_deg": 0.3, "overshoot_deg": 0.1, "settle_s": 0.1,
         "lag_s": 0.01, "volts_rms": 0.02, "heat_v2": 0.02, "sustained_v": 0.03, "hiss_v": 0.005, "ready_s": 0.1}
# law, measure, flights, at most this much of "now": what each improvement is for
GAINS = (("own:2", "lag_s", ("track",), 0.7), ("own:2", "jerk_degsss", ("step", "fast_pan"), 0.6),
         ("own:4", "rms_deg", ("sitl_lock", "turn", "gust"), 0.8), ("own:8", "trail_deg", ("follow", "sitl_follow"), 0.75))

# file, old text, new text, case of test_improvements that must fail
MUTATIONS = (
    ("smooth_target.cpp", "JERK_MAX * dt_s", "9.0f * JERK_MAX * dt_s", "smooth_target"),
    ("smooth_target.cpp", "constexpr float BRAKE = 2.0f", "constexpr float BRAKE = 6.0f", "smooth_target"),
    ("smooth_target.cpp", "1.5f * gap_s_);\n}\n\nfloat Goal_Stream::speed", "99.0f);\n}\n\nfloat Goal_Stream::speed", "goal_stream"),
    ("foresight.cpp", "trust_ -= 8.0f * dt_s * trust_;", "", "foresight"),
    ("foresight.cpp", "trust_ += 2.0f * dt_s * (1.0f - trust_);", "", "foresight"),
    ("foresight.cpp", "fresh ? trust_ * target", "true ? trust_ * target", "foresight"),
    ("foresight.cpp", "clamp(intent.rads, RATE_MAX)", "intent.rads", "foresight"),
    ("vehicle_sync.cpp", "best_ = age;", "best_ = 0;", "vehicle_sync"),
    ("vehicle_sync.cpp", "age * STRIDE", "0 * STRIDE", "vehicle_sync"),
    ("stabiliser.cpp", "l.kp >= 0.0f && l.kp <= 20.0f", "true", "measured_loops"),
    ("imu.cpp", "2.0f * DEPTH * k + k * k) * scale;\n        b1_", "2.0f * WIDTH * k + k * k) * scale;\n        b1_", "measured_loops"),
    ("stabiliser.cpp", "    if (has(LOOK_AHEAD)) {", "    if (true) {", "switched_off"),
    ("stabiliser.cpp", "q_v_[i] = clamp(q_v_[i], limit_v_[i]);  //", "//", "bounds"),
    ("stabiliser.cpp", "clamp(input.probe_v[i], PROBE_MAX_V)", "input.probe_v[i]", "bounds"),
)


def improvements(evidence):
    evidence.report.update(profile="synthetic plants, tests/bench_control.h", algorithm="stabiliser with improvements")
    gxx, out = evidence.tool("g++"), evidence.directory
    workers = ThreadPoolExecutor(int(os.environ.get("GIMBAL_JOBS", "3")))

    def link(name, flags, test, mcu=MCU):
        sources = [mcu / "core" / f"{unit}.cpp" for unit in CORE] + [mcu / "sim/gimbal_plant.cpp", mcu / "tests" / test]
        evidence.run([gxx, "-std=gnu++17", "-Wall", "-Wextra", "-ffp-contract=off", VOLTAGE, *flags, *sources, "-lm", "-o", out / name])
        return out / name

    def mutate(index, mutation):
        name, old, new, _ = mutation
        copy = out / f"mutation-{index}"
        for part in ("core", "sim", "tests", "tools"):
            shutil.copytree(MCU / part, copy / part, ignore=shutil.ignore_patterns("__pycache__", "renode", "data"))
        for header in MCU.glob("axis_pid.*"):
            shutil.copy(header, copy)
        text = (copy / "core" / name).read_text()
        if text.count(old) != 1:
            raise RuntimeError(f"mutation text not found once: {old}")
        (copy / "core" / name).write_text(text.replace(old, new))
        return link(f"mutant-{index}", ["-O2", "-w"], "test_improvements.cpp", copy)

    tests = {mode: workers.submit(link, f"test-{mode}", flags, "test_improvements.cpp") for mode, flags in build.HOST_MODES.items()}
    bench_job = workers.submit(link, "bench", ["-O2"], "bench_control.cpp")
    mutants = [workers.submit(mutate, i, m) for i, m in enumerate(MUTATIONS)]
    for mode, job in tests.items():
        done = evidence.run([job.result()], check=False)
        found = evidence.collect(done.stdout, mode)
        evidence.check("BETTER-BUILD", f"{mode} exit status with checks", done.returncode == 0 and found > 0, 0, done.returncode)
    for (name, old, _, case), job in zip(MUTATIONS, mutants):
        rows = [json.loads(line) for line in evidence.run([job.result()], check=False).stdout.splitlines() if line.startswith("{")]
        evidence.check("BETTER-NEGATIVE", f"{case} notices a broken {name}: {old.strip()[:40]}",
                       any(r["test"] == case and r["status"] == "fail" for r in rows))

    environment = {"env": {**os.environ, "GIMBAL_SITL_FLIGHTS": str(MCU / "tests/data/sitl_flights.csv")}}
    environment["env"].pop("GIMBAL_BENCH_RANGES", None)
    bench = bench_job.result()
    jobs = [workers.submit(evidence.run, [bench, str(seed), "1", *LAWS], **environment) for seed in range(int(SEEDS[0]), int(SEEDS[1]) + 1)]
    (out / "bench.jsonl").write_text("".join(job.result().stdout for job in jobs))
    runs, _, _ = bench_report.load([out / "bench.jsonl"])
    values = {" ".join(map(str, key)): {m: row[m] for m in FLOOR} for key, row in runs.items()}
    if "--record" in sys.argv:
        RECORD.write_text("{\n" + ",\n".join(f"{json.dumps(k)}: {json.dumps(v)}" for k, v in sorted(values.items())) + "\n}\n")
    record = json.loads(RECORD.read_text())
    evidence.check("BETTER-RECORD", "the same flights as in the record", sorted(record) == sorted(values), len(record), len(values))
    for law in LAWS:
        for measure, floor in FLOOR.items():
            pairs = [(values[k][measure], record[k][measure], k) for k in record if k in values and k.split()[0] == law]
            worse = [f"{k}: {was} to {now}" for now, was, k in pairs if now > 1.25 * was + 2 * floor]
            mean = statistics.fmean(p[0] for p in pairs), statistics.fmean(p[1] for p in pairs)
            evidence.check("BETTER-RECORD", f"{law}: {measure} no worse than recorded", not worse and mean[0] <= 1.03 * mean[1] + 0.1 * floor,
                           mean[1], [mean[0], *worse[:3]])

    def figures(law, measure, kinds):
        return {k[1:]: row[measure] for k, row in runs.items() if k[0] == law and k[2] in kinds}
    for law, measure, kinds, most in GAINS:
        new, old = figures(law, measure, kinds), figures("now", measure, kinds)
        ratio = statistics.fmean(new.values()) / statistics.fmean(old.values())
        evidence.check("BETTER-GAIN", f"{law} lowers {measure} in {', '.join(kinds)}", ratio <= most, most, round(ratio, 3))
    for law in ("own:2", "own:4", "own:8", "own:14"):
        for measure, floor in FLOOR.items():
            # A camera that turns with the aircraft sooner also turns faster, which is what following asks for.
            kinds = [k for k in bench_report.MEASURES[measure] if not (k in bench_report.FOLLOW and measure == "blur_degs")]
            new, old = figures(law, measure, kinds), figures("now", measure, kinds)
            middle = statistics.median(new.values()), statistics.median(old.values())
            evidence.check("BETTER-GAIN", f"{law} costs nothing in {measure}", middle[0] <= 1.05 * middle[1] + 0.5 * floor, middle[1], middle[0])
    tiers(evidence)


def tiers(evidence):
    """Size and time of the whole chain for each class of controller. A profile that does not fit fails."""
    limits = json.loads((MCU / "tests/controller_tiers.json").read_text())
    for name, tier in limits.items():
        place = evidence.directory / f"arm-{name.replace(' ', '-')}"
        place.mkdir()
        flags = [*tier["flags"], "-mthumb", "-Os", "-ffreestanding", "-ffunction-sections", "-fdata-sections", VOLTAGE,
                 f"-DFIXTURE_IMPROVEMENTS={tier['improvements']}", f"-DFIXTURE_TICK_HZ={tier['tick_hz']}"]
        objects = [place / "axis_pid.o"]
        evidence.run([build.arm_tool(evidence, "gcc"), "-std=c11", *flags, "-c", MCU / "axis_pid.c", "-o", objects[0]])
        for source in [*(MCU / "core" / f"{unit}.cpp" for unit in (*CORE, *CHAIN)), MCU / "boards/sim_a8_voltage/profile.cpp",
                       MCU / "tests/stabiliser_fixture.cpp"]:
            objects.append(place / f"{source.parent.name}-{source.stem}.o")
            evidence.run([build.arm_tool(evidence, "g++"), *build.CXX_FLAGS, *flags, "-c", source, "-o", objects[-1]])
        elf = place / "image.elf"
        evidence.run([build.arm_tool(evidence, "g++"), *flags, "-nostartfiles", "--specs=nosys.specs", "--specs=nano.specs",
                      "-Wl,--gc-sections", "-Wl,-n", "-T", MCU / "tests/link_fixture.ld", *objects, "-lm", "-o", elf])
        size = [int(x) for x in evidence.run([build.arm_tool(evidence, "size"), elf]).stdout.splitlines()[1].split()[:3]]
        cost = json.loads(evidence.run([REPLAY_PYTHON, "-B", MCU / "tests/count_instructions.py", elf, build.ARM + "objdump"]).stdout)
        budget = tier["clock_mhz"] * 1e6 / tier["tick_hz"] * tier["share"]
        fits = cost["worst_cycles_estimate"] <= budget and size[0] + size[1] <= tier["flash_bytes"] and size[1] + size[2] <= tier["ram_bytes"]
        seen = {"worst_cycles": cost["worst_cycles_estimate"], "of": round(budget), "worst_us": round(cost["worst_cycles_estimate"] / tier["clock_mhz"], 1),
                "mean_us": round(cost["mean_cycles_estimate"] / tier["clock_mhz"], 1), "flash": size[0] + size[1], "ram": size[1] + size[2]}
        evidence.report["resources"].append({"tier": name, **seen})
        print("tier", name, json.dumps(seen))
        evidence.check("BETTER-TIER", f"{name} {'fits' if tier.get('fits', True) else 'is refused'}", fits == tier.get("fits", True), True, seen)


if __name__ == "__main__":
    sys.exit(run_task("improvements", ("BETTER-SMOOTH", "BETTER-AHEAD", "BETTER-SYNC", "BETTER-LOOPS", "BETTER-OFF", "BETTER-BOUNDS", "BETTER-BUILD",
                                       "BETTER-NEGATIVE", "BETTER-RECORD", "BETTER-GAIN", "BETTER-TIER"), improvements))
