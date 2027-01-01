"""Run the self-update scenarios and negative controls in parallel processes.

run.py [NAME ...]     all, or only the named scenarios and controls
Needs Unicorn 2, the Arm compiler and A8_MCU_IMAGE.
"""
import functools
import os
import pickle
import subprocess
import sys
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import rig
import scenarios
from rig import ROOT, SHORT_TIMES

WORK = Path(os.environ.get("SELFUPDATE_WORK", ROOT / "build/selfupdate_test"))
RECEIVER, STAGE, STORE = "selfupdate/receiver.cpp", "selfupdate/stage.cpp", "selfupdate/store.cpp"
STARTUP, MAIN = "boards/siyi_a8/startup.cpp", "boards/siyi_a8/main.cpp"
DELAY = "RESET_DELAY_US = 50000;"

# The good builds differ in one harmless constant, so that their hashes differ.
VARIANTS = {
    "old": [],
    "new": [(RECEIVER, DELAY, "RESET_DELAY_US = 50001;")],
    "newer": [(RECEIVER, DELAY, "RESET_DELAY_US = 50002;")],
    "crash": [(STARTUP, "    watchdog_start();\n", '    watchdog_start();\n    __asm volatile("udf #0");\n')],
    "hang": [(STARTUP, "    watchdog_start();\n", "    watchdog_start();\n    for (;;) {\n    }\n")],
    "fed": [(MAIN, "    for (;;) {\n        main_passes", "    for (;;) {\n        watchdog_feed();\n"
             "        main_passes = main_passes + 1;\n        __asm volatile(\"wfi\");\n        continue;\n        main_passes")],
    "sick": [(MAIN, "HEALTHY_US = 300000;", "HEALTHY_US = 4000000000;")],
    "deaf": [("boards/siyi_a8/integration.cpp", "update_poll(now_us, data, from_camera)",
              "update_poll(now_us, data, 0)")],
    # The next three pass as healthy. begin_broken refuses every update, late_hang stops with interrupts
    # off 1.5 s after its start, and eager_broken calls itself healthy at once and refuses updates.
    "begin_broken": [(RECEIVER, "    if (!header_ok(header, spare_slot())) {", "    if (true) {")],
    "late_hang": [(MAIN, "        main_passes = main_passes + 1;\n", "        main_passes = main_passes + 1;\n"
                   "        if (time_us() > 1500000) {\n            __asm volatile(\"cpsid i\");\n"
                   "            for (;;) {\n            }\n        }\n")],
    "eager_broken": [(MAIN, "    clock_init();\n", "    boot_guard_mark_healthy(false);\n    clock_init();\n"),
                     (RECEIVER, "    if (!header_ok(header, spare_slot())) {", "    if (true) {")],
    # The bench build, which drives once a test opens its gate. test_stuck reports motors that stay on.
    "driving": [("boards/siyi_a8/board.h", "#define SIYI_A8_MOTOR_UNLOCK 0", "#define SIYI_A8_MOTOR_UNLOCK 1"),
                ("boards/siyi_a8/motor.cpp", "extern \"C\" {\nvolatile uint32_t motor_bench_permits;",
                 "extern \"C\" {\nvolatile uint32_t test_stuck;\nvolatile uint32_t motor_bench_permits;"),
                ("boards/siyi_a8/motor.cpp", "return stage == Stage::ACTIVE;", "return stage == Stage::ACTIVE || test_stuck != 0;")],
    "motors": [("boards/siyi_a8/motor.cpp", "bool motor_active()\n{\n    return false;\n}", "bool motor_active()\n{\n    return true;\n}")],
}


class Context:
    """Builds of one source tree, which may have a safety rule removed."""

    def __init__(self, name="normal", *changes, sender=()):
        self.name, self.changes, self.sender = name, changes, sender
        self.directory = WORK / name
        self.library = self.directory / "sender.so"

    def build(self, variant):
        base = WORK / "normal/old"
        if self.name == "release":      # real times
            changes = [(f, a, b.replace("300000;", "5000000;") if f == MAIN else b)
                       for f, a, b in VARIANTS[variant]]
            rig.build_tree(self.directory / variant, *changes)
        elif (self.name, variant) == ("normal", "old"):
            rig.build_tree(base, *SHORT_TIMES)
        else:
            rig.build_tree(self.directory / variant, *VARIANTS[variant], *self.changes, base=base)

    def build_plain(self):
        """The default application, without this feature."""
        subprocess.run(["make", "-s", "-f", "gimbal_mcu/boards/siyi_a8/build.mk", f"OUT={self.directory / 'plain'}"],
                       cwd=ROOT, check=True, capture_output=True)
        rig.names_of(self.directory / "plain/app.elf", self.directory / "plain/names.json")

    def build_sender(self):
        self.directory.mkdir(parents=True, exist_ok=True)
        text = (ROOT / "gimbal_mcu/selfupdate/camera_sender.cpp").read_text()
        for old, new in self.sender:
            assert text.count(old) == 1, old
            text = text.replace(old, new)
        source = self.directory / "camera_sender.cpp"
        source.write_text('#include <stdio.h>\nextern "C" int test_rename(const char *, const char *);\n'
                          + text.replace(" rename(", " test_rename("))
        update = ROOT / "gimbal_mcu/selfupdate"
        subprocess.run(["g++", "-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{update}", source,
                        update / "sha256.cpp", ROOT / "gimbal_mcu/tests/selfupdate/sender_abi.cpp", "-o",
                        self.library], check=True)

    @functools.cache
    def variant(self, name):
        return rig.Build(self.directory / name)

    old = property(lambda self: self.variant("old"))
    new = property(lambda self: self.variant("new"))
    newer = property(lambda self: self.variant("newer"))

    def record(self):
        (self.directory / "recorded.pickle").write_bytes(pickle.dumps(scenarios.record_update(self)))

    def recorded(self):
        return pickle.loads((self.directory / "recorded.pickle").read_bytes())


SHARDS = 8
SCENARIOS = {name: (getattr(scenarios, name), {}) for name in (
    "regions_do_not_overlap guard_page_across_stock power_dips_are_not_crashes sha256_of_every_length updates_from_card updates_over_a_bad_link block_rules wrong_image_is_refused refusals motors_block_updates "
    "crash_rolls_back hang_rolls_back sick_image_rolls_back deaf_image_rolls_back hang_with_watchdog_fed "
    "crash_after_confirmation short_power_cycles_reach_the_loader cut_then_update "
    "damaged_journal damaged_images flash_that_refuses handoff_state usb_routes loader_refuses_slot_image "
    "second_transfer_before_restart card_rules silent_gimbal camera_restarts "
    "one_misread_of_the_image one_misread_of_the_header no_erase_with_motors_on "
    "confirmed_image_can_be_updated late_hang_falls_back late_hang_is_not_confirmed_then_kept "
    "power_cycles_reach_the_loader_from_any_image arming_after_finish_releases_the_gimbal "
    "last_attempt_result_is_true camera_cut_inside_a_block crash_with_worn_journal_reaches_usb "
    "lost_journal_keeps_the_confirmed_image package_copied_again_is_installed "
    "card_moved_to_a_second_gimbal_installs two_senders one_misread_of_the_journal "
    "fallback_after_eight_unfinished_starts checked_image_waits_for_the_request long_run_forgives_crashes "
    "motors_that_start_during_begin image_size_limit updates_leave_saved_pages_alone "
    "motors_held_during_trial motors_held_during_transfer outputs_off_at_restart "
    "abort_ends_a_checked_session torn_record_needs_its_crc faults_in_single_flash_operations "
    "confirmation_that_cannot_be_recorded last_resort_overwrites_the_ready_word "
    "watchdog_is_fed_around_long_work probe_before_healthy_does_not_count counts_follow_the_right_image "
    "missing_handoff_is_a_trial no_erase_by_an_application_that_drives stale_supply_reading "
    "one_fault_is_counted_once flash_reads_tolerate_bus_faults late_status_is_not_believed "
    "card_that_loses_writes package_of_two_builds arming_during_a_transfer_ends_it_at_once ").split()}
SCENARIOS |= {f"cuts_while_deciding_{n}": (scenarios.cuts_while_deciding, dict(used=n)) for n in (1, 64, 128)}
SCENARIOS |= {f"power_cuts_{n}": (scenarios.power_cuts, dict(share=n, shares=SHARDS)) for n in range(SHARDS)}

# Each control removes one rule. The named scenario must then fail with an assertion.
CONTROLS = {
    "no_hash_at_start": ("damaged_images", ["old", "new"], [
        (STORE, "return same_bytes(digest, header.sha256, sizeof(digest));", "return true;")]),
    "no_hash_after_transfer": ("wrong_image_is_refused", ["old", "new"], [
        (RECEIVER, "!same_bytes(digest, incoming.sha256, sizeof(digest)) ||", "")]),
    "no_vector_check": ("wrong_image_is_refused", ["old", "new"], [
        (RECEIVER, "!slot_vectors_ok(spare_slot(), incoming.image_size) ||", "")]),
    "no_journal_crc": ("torn_record_needs_its_crc", ["old", "new"], [
        (STORE, "record.crc == crc32(&record, offsetof(Record, crc)) &&", "")]),
    "journal_erases_newest_page": ("cuts_while_deciding_128", ["old", "new"], [
        (STORE, "const uint32_t other = 1 - home;", "const uint32_t other = home;")]),
    "trial_not_counted": ("crash_rolls_back", ["old", "new", "crash"], [
        (STAGE, "            s.starts++;", "")]),
    "uncounted_trial_runs": ("flash_that_refuses", ["old", "new"], [
        (STAGE, "if (journal_write(s, RESERVE, true)) {\n                launch", "if (journal_write(s, RESERVE, true) || true) {\n                launch")]),
    "no_fallback": ("crash_after_confirmation", ["old", "crash"], [
        (STAGE, "if ((failing || !usable) && s.previous_ok", "if ((failing || !usable) && false && s.previous_ok")]),
    "no_motor_gate": ("motors_held_during_transfer", ["old", "new", "driving"], [
        (RECEIVER, "if (Siyi_A8::motor_active()) {\n        return Code::MOTORS_ACTIVE;\n    }\n    // Stock", "if (false) {\n        return Code::MOTORS_ACTIVE;\n    }\n    // Stock")]),
    "motors_start_after_the_check": ("motors_that_start_during_begin", ["old", "new", "driving"], [
        (RECEIVER, "    hold = true;\n    if (Siyi_A8::motor_active()) {", "    hold = true;\n    if (false) {")]),
    "no_supply_gate": ("refusals", ["old", "new"], [
        (RECEIVER, "return good ? Code::OK : Code::LOW_SUPPLY;", "return (void)good, Code::OK;")]),
    "stuck_flash_waits_each_time": ("flash_that_refuses", ["old", "new"], [
        (STORE, "    if (flash_busy()) {\n        return false;\n    }\n", "    flash_wait();\n")]),
    "crash_without_evidence": ("power_dips_are_not_crashes", ["old", "new"], [
        (STAGE, "if (crashed && s.candidate", "if ((crashed || warm) && s.candidate")]),
    "no_health_gate": ("refusals", ["old", "new"], [
        (RECEIVER, "if (trial || !healthy) {", "if (false) {")]),
    "no_offset_check": ("block_rules", ["old", "new"], [
        (RECEIVER, "if (word_at(payload + 4) != next_offset) {", "if (false) {")]),
    "no_frame_crc": ("block_rules", ["old", "new"], [
        (RECEIVER, "if (word_at(frame + FRAME_HEAD + length) != crc32(frame + 2, FRAME_HEAD - 2 + length)) {",
         "if (false) {")]),
    "rejected_build_accepted": ("crash_rolls_back", ["old", "new", "crash"], [
        (RECEIVER, "if (same_bytes(s.rejected, header.build, BUILD_ID)) {", "if (false) {")]),
    "confirmed_without_camera": ("deaf_image_rolls_back", ["old", "new", "deaf"], [
        (RECEIVER, "if (healthy && updatable && ", "if (healthy && ")]),
    "confirmed_without_health": ("sick_image_rolls_back", ["old", "new", "sick"], [
        (RECEIVER, "if (healthy && updatable && now - healthy_since >= TRIAL_HEALTHY_US) {",
         "if (now > 1000000) {")]),
    "slot_image_has_loader_marker": ("loader_refuses_slot_image", ["old", "new"], [
        (STARTUP, " || SIYI_A8_SELF_UPDATE", ""),
        (STORE, "return reg32(base + MARKER_OFFSET) == 0;", "return true;")]),
    "fallback_one_start_later": ("fallback_after_eight_unfinished_starts", ["old", "new"], [
        (STAGE, "FALLBACK_UNFINISHED = 8", "FALLBACK_UNFINISHED = 9")]),
    "no_reserve_in_journal": ("no_erase_with_motors_on", ["old", "motors"], [
        (STAGE, "RESERVE = 4;", "RESERVE = 0;")]),
    "image_read_once": ("one_misread_of_the_image", ["old"], [(STORE, "READS = 3;", "READS = 1;")]),
    "late_crashes_forgotten": ("late_hang_falls_back", ["old", "late_hang"], [
        (STAGE, "    count(s.failures, crashes);\n", "")]),
    "healthy_at_once": ("power_cycles_reach_the_loader_from_any_image", ["old", "new", "eager_broken"], [
        (RECEIVER, "if (time_us() < HEALTHY_EARLIEST_US) {", "if (false) {")]),
    "uncounted_crashes_lost": ("crash_with_worn_journal_reaches_usb", ["old", "crash"], [
        (STAGE, "h.uncounted = uncounted;", "h.uncounted = 0;")]),
    "marks_ignored": ("lost_journal_keeps_the_confirmed_image", ["old", "new", "sick"], [
        (STAGE, "slot_confirmed(slot) > slot_confirmed(best)", "false")]),
    "partial_frame_kept": ("camera_cut_inside_a_block", ["old", "new"], [
        (RECEIVER, "now - last_byte > FRAME_GAP_US", "false")]),
    "sender_does_not_abort": ("arming_after_finish_releases_the_gimbal", ["old", "new"], [], [
        ("        ask(link, ABORT, nullptr, 0, ignored);  // frees", "        (void)ignored;  // frees")]),
    "card_result_ignored": ("updates_from_card", ["old", "new", "newer"], [], [
        ('if (previous["package_sha256"] == sha && (!answered || previous["gimbal"] == gimbal)) {', "if (false) {")]),
    "card_attempts_unlimited": ("card_rules", ["old", "new"], [], [
        ("if (attempts >= ATTEMPTS) {", "if (false) {")]),
    "sends_while_armed": ("card_rules", ["old", "new"], [], [
        ("status.trial != 0 ||\n        !link.vehicle_disarmed(link.context)) {", "status.trial != 0) {")]),
}

# The assertion each control must cause, so that an unrelated failure does not count.
EXPECTED = {
    "motors_start_after_the_check": "began with motors on",
    "no_hash_at_start": "started a damaged trial image",
    "no_hash_after_transfer": "'code': 'OK'",
    "no_vector_check": "accepted",
    "no_journal_crc": "a damaged record was believed",
    "journal_erases_newest_page": "choices",
    "trial_not_counted": "was not rolled back",
    "uncounted_trial_runs": "(1, True)",
    "no_fallback": "(1, False)",
    "no_motor_gate": "wrote with motors on",
    "no_health_gate": "'healthy': 0",
    "no_supply_gate": "low supply",
    "stuck_flash_waits_each_time": "stuck flash",
    "crash_without_evidence": "fell back after power dips",
    "no_offset_check": "'code': 'OK'",
    "no_frame_crc": "answered a damaged block",
    "rejected_build_accepted": "a failed image was accepted again",
    "confirmed_without_camera": "deaf was not rolled back",
    "confirmed_without_health": "sick was not rolled back",
    "slot_image_has_loader_marker": "the loader accepted a slot image",
    "fallback_one_start_later": "False",
    "no_reserve_in_journal": "no room for the healthy mark",
    "image_read_once": "one wrong read",
    "late_crashes_forgotten": "still on the bad image",
    "healthy_at_once": "not in the loader",
    "uncounted_crashes_lost": "the crash count is never kept",
    "marks_ignored": "chose the rejected image",
    "partial_frame_kept": "was swallowed",
    "sender_does_not_abort": "session still open",
    "card_result_ignored": "installed again",
    "card_attempts_unlimited": "'attempts': '4'",
    "sends_while_armed": "'attempts': '1'",
}

# Longer cases for the compute cluster, see cluster.py.
SWEEP_SHARDS = 32
# Every erase, journal word and header word, and one image word in 16.
SWEEPS = {f"sweep_cuts_{n}": (scenarios.power_cuts, dict(share=n, shares=SWEEP_SHARDS, every=16, seeds=8))
          for n in range(SWEEP_SHARDS)}
SWEEPS |= {f"sweep_deciding_{n}": (scenarios.cuts_while_deciding, dict(used=n, trial_starts=range(4)))
           for n in (1, 2, 32, 62, 63, 64, 65, 96, 126, 127, 128)}
SWEEPS |= {"release_updates_from_card": (scenarios.updates_from_card, {}),
           "release_deaf_rolls_back": (scenarios.release_deaf_rolls_back, {})}
RELEASE = ["old", "new", "newer", "deaf"]


def context_of(name):
    if name.startswith("release_"):
        return Context("release")
    if name not in CONTROLS:
        return Context()
    _, _, changes, *sender = CONTROLS[name]
    return Context(name, *changes, sender=sender[0] if sender else ())


def prepare(name, variant):
    """One build. The variant None is the camera sender."""
    context = context_of(name)
    if variant is None:
        context.build_sender()
    elif variant == "plain":
        context.build_plain()
    else:
        context.build(variant)


def record():
    Context().record()


def prepare_all(pool, names):
    pool.submit(prepare, "normal", "old").result()
    tasks = [("normal", v) for v in [*VARIANTS][1:] + [None, "plain"]]
    tasks += [(n, v) for n in names if n in CONTROLS for v in CONTROLS[n][1] + [None]]
    if any(n.startswith("release_") for n in names):
        tasks += [("release_", v) for v in RELEASE + [None]]
    list(pool.map(prepare, *zip(*tasks)))
    pool.submit(record).result()


def execute(name):
    start = time.time()
    function, options = (SCENARIOS | SWEEPS)[CONTROLS[name][0] if name in CONTROLS else name]
    error = None
    try:
        function(context_of(name), **options)
    except AssertionError as failure:
        error = str(failure)[:300]
    except Exception:
        error = "ERROR " + traceback.format_exc()[-900:]
    return name, error, time.time() - start


def main(names):
    names = names or [*CONTROLS, *SCENARIOS]
    failures = 0
    start = time.time()
    with ProcessPoolExecutor(max_workers=int(os.environ.get("SELFUPDATE_JOBS", 4))) as pool:
        if "SELFUPDATE_PREBUILT" in os.environ:
            for name in sorted({context_of(n).name for n in names}):
                context_of(name if name in CONTROLS else "release_" if name == "release" else "").build_sender()
        else:
            prepare_all(pool, names)
        print(f"builds ready after {time.time() - start:.0f} s", flush=True)
        for job in as_completed([pool.submit(execute, name) for name in names]):
            name, error, seconds = job.result()
            if name in CONTROLS:
                good = error is not None and not error.startswith("ERROR") and EXPECTED[name] in error
                print(f"{'ok  ' if good else 'FAIL'} control {name} ({seconds:.0f} s): {error}", flush=True)
            else:
                good = error is None
                print(f"{'ok  ' if good else 'FAIL'} {name} ({seconds:.0f} s){'' if good else ': ' + error}", flush=True)
            failures += not good
    print(f"{len(names) - failures} of {len(names)} passed in {time.time() - start:.0f} s")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
