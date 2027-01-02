"""Breaks the rig in one place at a time and expects the named test to fail.

    python3 -m gimbal_mcu.rig.mutants [jobs] [text]       about 30 minutes of processor time
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
# file, old text, new text, test
MUTANTS = (
    ("measure.py", "- 0.5) * lens.readout_s", "- 0.5) * -lens.readout_s", "Measurement.test_rolling_shutter_is_undone_and_its_time_is_found"),
    ("measure.py", "lens.matrix, lens.distortion, None, None,", "lens.matrix, 0 * lens.distortion, None, None,", "Measurement.test_drawn_images_through_a_measured_lens"),
    ("measure.py", "np.ptp(c.ids // (COLUMNS - 1))) < 2", "np.ptp(c.ids // (COLUMNS - 1))) < 0", "Measurement.test_part_of_a_board_is_enough_and_less_is_refused"),
    ("measure.py", "timing.mount.T for p in used", "LENS_TO_GIMBAL.T for p in used", "Measurement.test_motion_is_right_to_hundredths_of_a_degree"),
    ("measure.py", "np.array([-1, 1, 1])", "np.array([1, 1, 1])", "Measurement.test_motion_is_right_to_hundredths_of_a_degree"),
    ("measure.py", "timing.jitter_s = float(", "_ = float(", "Measurement.test_time_stamps_that_wait_for_the_network_are_noticed"),
    ("measure.py", "or sigma > 0.004:", "or False:", "Measurement.test_no_wiggle_no_answer"),
    ("stream.py", "self.lost += (number - self.expected) & 0xFFFF", "pass", "Telemetry.test_damage_and_loss"),
    ("stream.py", "self.pending = buf[i:]", "self.pending = b''", "Telemetry.test_layout_and_rate"),
    ("bench_stream.h", "AVERAGE = 4", "AVERAGE = 5", "Telemetry.test_layout_and_rate"),
    ("bench_guard.h", "if (current_ms_ >= 20)", "if (false)", "Safety.test_each_rule_of_the_gimbal_alone"),
    ("bench_guard.h", "if (rate_ms_ >= 5)", "if (false)", "Safety.test_each_rule_of_the_gimbal_alone"),
    ("bench_guard.h", "if (joint) trip", "if (false) trip", "Safety.test_each_rule_of_the_gimbal_alone"),
    ("bench_guard.h", "if (s.temperature_c > limits_.temperature_c)", "if (false)", "Safety.test_each_rule_of_the_gimbal_alone"),
    ("bench_guard.h", "s.supply_v > limits_.supply_max_v", "false", "Safety.test_each_rule_of_the_gimbal_alone"),
    ("bench_guard.h", "if (!isfinite(total))", "if (false)", "Safety.test_each_rule_of_the_gimbal_alone"),
    ("bench_guard.h", "++silent_ms_ > limits_.silence_ms", "false", "Safety.test_silence_and_run_time_in_the_gimbal"),
    ("bench_guard.h", "++ran_ms_ > limits_.run_ms", "false", "Safety.test_silence_and_run_time_in_the_gimbal"),
    *(("safety.py", f'trip("{rule}")', "pass", "Safety.test_each_rule_of_the_computer_alone") for rule in
      ("gains", "supply", "temperature", "heat rising", "rate", "joint", "current", "current rising", "shaking")),
    ("safety.py", 'self.found.append("video lost")', "pass", "Safety.test_each_rule_of_the_computer_alone"),
    ("safety.py", 'self.found.append("telemetry lost")', "pass", "Safety.test_each_rule_of_the_computer_alone"),
    ("safety.py", 'self.found.append("run time")       #', "pass       #", "Safety.test_run_time_on_the_computer"),
    ("safety.py", 'if not words or b"x" in words:', 'if not words:\n            return 0\n        if b"x" in words:', "Safety.test_the_power_is_cut_when_the_program_dies"),
    ("safety.py", "[0], [], [], patience_s)", "[0], [], [], 60)", "Safety.test_the_power_is_cut_when_the_program_dies"),
    ("runner.py", "raw.append(gimbal.motors_off())", "pass", "Safety.test_an_error_in_the_program_turns_the_motors_off"),
    ("runner.py", "if gimbal.firmware not in approved:", "if False:", "Records.test_what_may_run_on_real_hardware"),
    ("runner.py", 'motion.name.startswith("sweep") or motion.base', "False", "Records.test_what_may_run_on_real_hardware"),
    ("runner.py", 'not r["stop"] for r in mine', "not r['stop'] for r in history", "Records.test_what_may_run_on_real_hardware"),
    ("runner.py", "corners = [measure.Corners(ids[e - n:e]", "corners = [measure.Corners(ids[:n]", "Records.test_a_run_can_be_repeated_from_its_file"),
    ("rig_sim.cpp", "(a == ROLL ? 1 : -1) * q_v[a]", "q_v[a]", "Tuning.test_the_measured_axis_is_the_true_one"),
    ("rig_sim.cpp", "s.sine_tick >= settle", "s.sine_tick < settle", "Tuning.test_the_measured_axis_is_the_true_one"),
    ("tune.py", "0.025 / tests", "0.3", "Tuning.test_luck_does_not_pass"),
    ("tune.py", "elif means[worst] > math.log(1 + WORSE):", "elif False:", "Tuning.test_one_motion_may_not_pay_for_the_others"),
    ("tune.py", 'self.store.keep(start, "the last check failed")\n            return start, verdict', "pass", "Tuning.test_a_failed_last_check_goes_back"),
    ("tune.py", "verdict = self.compare(start, best, held_back, blocks)", "verdict = self.compare(start, best, motions, blocks)", "Tuning.test_a_failed_last_check_goes_back"),
    ("gains.py", "if margin < ROOM:", "if False:", "Tuning.test_gains_that_come_near_to_instability_are_refused"),
    ("gains.py", "if not LIMITS[name][0] <= x <= LIMITS[name][1]:", "if False:", "Tuning.test_gains_that_come_near_to_instability_are_refused"),
    ("hardware.py", "if allow != ALLOW:", "if not allow:", "Real_Side.test_nothing_opens_without_the_words"),
    ("hardware.py", "self.motors_off()\n        raise runner.Refused", "return\n        raise runner.Refused", "Real_Side.test_firmware_without_the_requests_is_refused"),
)


def survived(mutant):
    name, old, new, test = mutant
    with tempfile.TemporaryDirectory(prefix="rig-mutant-") as folder:
        target = Path(folder) / "gimbal_mcu"
        for part in ("rig", "core", "sim", "drivers", "tools", "tests", "protocols"):
            shutil.copytree(ROOT / "gimbal_mcu" / part, target / part, ignore=shutil.ignore_patterns("__pycache__"))
        path = target / "rig" / name
        text = path.read_text()
        if text.count(old) != 1:
            return f"{name}: {old!r} is there {text.count(old)} times"
        path.write_text(text.replace(old, new))
        # Only a failed or broken test counts, not a module that no longer loads.
        result = subprocess.run([sys.executable, "-m", "unittest", f"gimbal_mcu.rig.test_rig.{test}"], cwd=folder,
                                capture_output=True, text=True)
        if "Ran 1 test" not in result.stderr or "FAILED" not in result.stderr:
            return f"{name}: {old!r} survived {test}"
    return None


if __name__ == "__main__":
    if len(sys.argv) > 2:       # only those with this text
        MUTANTS = [m for m in MUTANTS if sys.argv[2] in " ".join(m)]
    with ThreadPoolExecutor(int(sys.argv[1]) if len(sys.argv) > 1 else 2) as pool:
        left = [text for text in pool.map(survived, MUTANTS) if text]
    print("\n".join(left) or f"all {len(MUTANTS)} broken versions were noticed")
    sys.exit(bool(left))
