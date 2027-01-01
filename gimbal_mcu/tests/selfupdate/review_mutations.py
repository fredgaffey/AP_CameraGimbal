"""Mutate one rule at a time and run every scenario that needs no stock code on the cluster.

review_mutations.py OUT_DIR [list | NAME ...]     submits group $GROUP, or gsu-mutants
CASES=quick or slow takes only those cases. A job that passes means no test notices the mutation.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

GROUP = os.environ.get("GROUP", "gsu-mutants")
ROOT = Path(__file__).resolve().parents[3]
STAGE, STORE, RECEIVER, SENDER = (f"selfupdate/{n}.cpp" for n in ("stage", "store", "receiver", "camera_sender"))
MAIN = "boards/siyi_a8/main.cpp"
M = {
    # The same runs without a change. A mutation counts as caught only if these pass.
    "unmutated_stage": (STAGE, "TRIAL_STARTS = 3", "TRIAL_STARTS = 3"),
    "unmutated_receiver": (RECEIVER, "TRIAL_TIMEOUT_US = 120000000;", "TRIAL_TIMEOUT_US = 120000000;"),
    "store_no_crc": (STORE, "record.crc == crc32(&record, offsetof(Record, crc)) &&", ""),
    "stage_trial_starts_4": (STAGE, "TRIAL_STARTS = 3", "TRIAL_STARTS = 4"),
    "stage_fallback_failures_4": (STAGE, "FALLBACK_FAILURES = 3", "FALLBACK_FAILURES = 4"),
    "stage_fallback_unfinished_9": (STAGE, "FALLBACK_UNFINISHED = 8", "FALLBACK_UNFINISHED = 9"),
    "stage_loader_crashes_9": (STAGE, "LOADER_CRASHES = 8", "LOADER_CRASHES = 9"),
    "stage_loader_unfinished_17": (STAGE, "LOADER_UNFINISHED = 16", "LOADER_UNFINISHED = 17"),
    "stage_no_watchdog_feed": (STAGE, "    reg32(IWDG_KEY) = 0xAAAA;  // the loader started it, about 5 s\n", ""),
    "stage_reject_keeps_previous": (STAGE, "    s.previous_ok = 0;\n", ""),
    "stage_reject_keeps_starts": (STAGE, "    s.starts = 0;\n    s.previous_ok", "    s.previous_ok"),
    "stage_watchdog_flag_ignored": (STAGE, "causes == 0 || (causes & RESET_BY_WATCHDOG) != 0", "causes == 0"),
    "stage_watchdog_needs_flag": (STAGE, "causes == 0 || (causes & RESET_BY_WATCHDOG) != 0", "(causes & RESET_BY_WATCHDOG) != 0"),
    "stage_ending_not_cleared": (STAGE, "    reg32(ENDING_ADDRESS) = 0;\n", ""),
    "stage_cookie_check_ignored": (STAGE, " && h.cookie_check == ~COOKIE", ""),
    "stage_fallback_keeps_crashes": (STAGE, "        s.crashes = 0;\n        s.failures = 0;", "        s.failures = 0;"),
    "stage_fallback_keeps_failures": (STAGE, "        s.failures = 0;\n        usable", "        usable"),
    "stage_fallback_not_marked": (STAGE, "            slot_mark_failed(failed);", "            (void)failed;"),
    "stage_uncounted_ignored": (STAGE, "|| uncounted >= LOADER_CRASHES ", ""),
    "stage_trial_crash_counted": (STAGE, "if (crashed && s.candidate == NO_SLOT) {", "if (crashed) {"),
    "stage_reserve_0": (STAGE, "RESERVE = 4;", "RESERVE = 0;"),
    "stage_always_warm": (STAGE, "h.warm = warm;", "h.warm = warm || true;"),
    "stage_uncounted_confirmed_refused": (STAGE, "            h.uncounted = uncounted;", "            factory_loader();"),
    "stage_no_lost_journal_choice": (STAGE, "s.active = known ? s.active : 0;", "known = true;\n        s.active = 0;"),
    "stage_interrupts_on": (STAGE, '        "cpsid i\\n"\n        "ldr r0', '        "cpsie i\\n"\n        "ldr r0'),
    "stage_image_not_checked_again_on_fallback": (STAGE, "s.previous_ok && slot_valid(1 - s.active, feed)", "s.previous_ok"),
    "store_used_record_overwritten": (STORE, "if (blank(record_at(index), sizeof(Record)) &&\n            flash_write", "if (flash_write"),
    "store_equal_sequence_last_wins": (STORE, "(found == TOTAL || record.sequence > best.sequence)) {\n            best", "(found == TOTAL || record.sequence >= best.sequence)) {\n            best"),
    "store_no_inverse": (STORE, "record.inverse == ~record.sequence &&", ""),
    "store_active_range": (STORE, " && s.active < SLOT_COUNT &&", " &&"),
    "store_candidate_range": (STORE, "(s.candidate == NO_SLOT || s.candidate == 1 - s.active) &&", ""),
    "store_one_try_after_erase": (STORE, "tries < 4", "tries < 1"),
    "store_erase_not_verified": (STORE, "if (blank(reinterpret_cast<const void *>(page), PAGE)) {", "if (true) {"),
    "store_erase_once": (STORE, "tries < 2", "tries < 1"),
    "store_program_not_verified": (STORE, "return reg32(address) == value;", "return true;"),
    "store_programs_used_word": (STORE, "if (reg32(address + i) != 0xFFFFFFFF ||\n            (word", "if ((word"),
    "store_bus_faults_not_ignored": (STORE, "reg32(SCB_CCR) = ccr_ | CCR_IGNORE_BUS_FAULTS;", "reg32(SCB_CCR) = ccr_; (void)CCR_IGNORE_BUS_FAULTS;"),
    "store_closed_slot_writable": (STORE, "(open_slots != 0 && inside(slot_base(open_slots - 1), SLOT_SIZE))", "inside(slot_base(0), 2 * SLOT_SIZE)"),
    "store_vector_past_end": (STORE, "vector >= base + image_size", "image_size == 0"),
    "store_vector_even": (STORE, "(vector & 1) == 0 || ", ""),
    "store_stack_alignment": (STORE, "stack % 8 != 0 || ", ""),
    "store_loader_keeps_cookie": (STORE, "        handoff().cookie = 0;\n", ""),
    "store_loader_no_overwrite": (STORE, "        program_word(STATE_PAGE, 0);\n", ""),
    "store_erase_when_busy": (STORE, "    if (flash_busy()) {\n        return;\n    }\n", ""),
    "receiver_previous_stays_ok": (RECEIVER, "    s.previous_ok = 0;\n", ""),
    "receiver_retire_failure_ignored": (RECEIVER, "    if (!record_state(s)) {\n        hold = false;\n        return Code::FLASH_FAILED;\n    }", "    record_state(s);"),
    "receiver_confirm_without_previous": (RECEIVER, "    s.previous_ok = 1;\n", ""),
    "receiver_confirm_keeps_counts": (RECEIVER, "    s.starts = s.crashes = s.unfinished = s.failures = 0;\n", ""),
    "receiver_confirm_failure_ignored": (RECEIVER, "        restart();  // trying", "        // trying"),
    "receiver_no_session_timeout": (RECEIVER, "phase != Phase::IDLE && reset_at == 0 && now - last_frame > SESSION_TIMEOUT_US", "false && now - last_frame > SESSION_TIMEOUT_US"),
    "receiver_no_feed_before_begin_erase": (RECEIVER, "    Siyi_A8::watchdog_feed();  // one", "    // one"),
    "receiver_no_feed_before_page_erase": (RECEIVER, "        Siyi_A8::watchdog_feed();\n    }\n    if ((address", "    }\n    if ((address"),
    "receiver_trial_allows_motors": (RECEIVER, "        hold = trial = on_trial();\n", "        trial = on_trial();\n        hold = false;\n"),
    "main_motors_not_gated": (MAIN, "    if (!Self_Update::update_holds_motors())\n", "    if (true)\n"),
    "receiver_session_allows_motors": (RECEIVER, "    hold = true;\n    if (Siyi_A8::motor_active()) {", "    if (Siyi_A8::motor_active()) {"),
    "receiver_begin_no_second_look": (RECEIVER, "    hold = true;\n    if (Siyi_A8::motor_active()) {", "    hold = true;\n    if (false) {"),
    "receiver_hold_never_ends": (RECEIVER, "    hold = trial;\n", "    hold = true;\n"),
    "receiver_motors_not_held": (RECEIVER, "    if (update_holds_motors()) {\n        Siyi_A8::motor_off();\n    }\n", ""),
    "receiver_abort_ignored_when_ready": (RECEIVER, "        if (reset_at == 0) {\n            stop_session();", "        if (phase != Phase::READY) {\n            stop_session();"),
    "receiver_abort_after_activate": (RECEIVER, "        if (reset_at == 0) {\n            stop_session();", "        if (true) {\n            stop_session();"),
    "receiver_forgives_at_once": (RECEIVER, "now - healthy_since >= STABLE_US", "true"),
    "receiver_erase_allowed_ignored": (RECEIVER, "const bool may_erase = erase_allowed && !motor_active();", "const bool may_erase = erase_allowed || true;"),
    "receiver_mark_early": (RECEIVER, "if (time_us() < HEALTHY_EARLIEST_US) {", "if (false) {"),
    "receiver_slot_not_marked": (RECEIVER, "    slot_mark_confirmed(own_slot());\n", ""),
    "receiver_heard_before_healthy": (RECEIVER, "updatable = updatable || healthy;", "updatable = true;"),
    "receiver_no_handoff_is_confirmed": (RECEIVER, "return !journal_read(s) || s.active != own_slot();", "return false && !journal_read(s);"),
    "receiver_old_supply_reading": (RECEIVER, " && now - adc.time_us < 200000", " && now != 0"),
    "receiver_gate_begin_only": (RECEIVER, "    if (allowed != Code::OK) {\n        return allowed;\n    }\n    switch", "    if (false) {\n        return allowed;\n    }\n    switch"),
    "receiver_activate_not_gated": (RECEIVER, "    if (allowed != Code::OK) {\n        return allowed;\n    }\n    switch", "    if (allowed != Code::OK && type != ACTIVATE) {\n        return allowed;\n    }\n    switch"),
    "receiver_begin_not_gated": (RECEIVER, "    if (allowed != Code::OK) {\n        return allowed;\n    }\n    if (phase", "    if (false) {\n        return allowed;\n    }\n    if (phase"),
    "receiver_restart_motors_on": (RECEIVER, "{\n    Siyi_A8::motor_off();\n    Siyi_A8::heater_output_kill();", "{"),
    "receiver_healthy_ignores_slot": (RECEIVER, " || s.active != own_slot() || s.unfinished == 0", " || s.unfinished == 0"),
    "sender_armed_during_transfer": (SENDER, "        if (!link.vehicle_disarmed(link.context)) {\n            message", "        if (false) {\n            message"),
    "sender_activates_while_armed": (SENDER, "    if (!link.vehicle_disarmed(link.context)) {\n        Status ignored;", "    if (false) {\n        Status ignored;"),
    "sender_no_read_back": (SENDER, "return synced && read_file(path, text.size(), back) && back.size() == text.size() &&\n           memcmp(back.data(), text.data(), text.size()) == 0;", "return synced;"),
    "sender_no_image_hash": (SENDER, "        if (!same_bytes(digest, header.sha256, sizeof(digest))) {", "        if (false) {"),
    "sender_builds_may_differ": (SENDER, " && same_bytes(package.header[0].build, package.header[1].build, BUILD_ID)", ""),
    "sender_reply_crc_ignored": (SENDER, "in[at + 5] == 0 &&\n                check == crc32(in + at + 2, FRAME_HEAD - 2 + sizeof(Status))", "in[at + 5] == 0"),
    "sender_reply_sequence_ignored": (SENDER, "                in[at + 3] == sequence && ", "                "),
    "sender_no_abort": (SENDER, "        ask(link, ABORT, nullptr, 0, ignored);\n", "        (void)ignored;\n"),
}


def one(out, name):
    file, old, new = M[name]
    tree = Path(out).resolve() / name
    shutil.rmtree(tree, ignore_errors=True)
    shutil.copytree(ROOT / "gimbal_mcu", tree / "gimbal_mcu", ignore=shutil.ignore_patterns("__pycache__", "docs", "sim"))
    shutil.copytree(ROOT / "include", tree / "include")
    path = tree / "gimbal_mcu" / file
    text = path.read_text()
    assert text.count(old) == 1, f"{name}: found {text.count(old)} times"
    path.write_text(text.replace(old, new))
    prepare = "with ProcessPoolExecutor(max_workers=2) as pool:\n    run.prepare_all(pool, names)\n"
    if file in (STAGE, SENDER):         # the slots stay as they are, so take the builds run.py made
        work = tree / "build/selfupdate_test/normal"
        shutil.copytree(ROOT / "build/selfupdate_test/normal", work)
        if file == STAGE:
            subprocess.run(["make", "-s", "-f", "gimbal_mcu/selfupdate/build.mk", f"OUT={tree / 'stage'}",
                            str(tree / "stage/stage.bin")], cwd=tree, check=True, capture_output=True)
            for target in work.glob("*/stage.bin"):
                shutil.copy(tree / "stage/stage.bin", target)
        prepare = "run.Context().build_sender()\nrun.Context().record()\n"
    program = ("import cluster, run, sys\nfrom pathlib import Path\nfrom concurrent.futures import ProcessPoolExecutor\n"
               "names = cluster.mutation_cases(run.SCENARIOS)\n" + prepare +
               f"cluster.bundle(Path({str(tree / 'bundle')!r}), names)\n")
    done = subprocess.run([sys.executable, "-B", "-c", program], cwd=tree / "gimbal_mcu/tests/selfupdate", text=True,
                          capture_output=True)
    if done.returncode:
        print(f"{name}: stopped before the scenarios: {done.stderr.strip().splitlines()[-1][:250]}", flush=True)
        shutil.rmtree(tree)
        return
    command = ("export SELFUPDATE_PREBUILT=1 A8_MCU_IMAGE=$PWD/controller.bin; tar -xJf build.tar.xz; python3 -m pip install -q --target pylib "
               "unicorn==2.1.4 && PYTHONPATH=pylib python3 -B gimbal_mcu/tests/selfupdate/run.py "
               "$(cat cases) | grep -v '^ok' | cut -c1-260")
    import json
    cases = json.loads(subprocess.run([sys.executable, "-B", "-c", "import cluster, run, json; print(json.dumps("
                                       "cluster.mutation_cases(run.SCENARIOS)))"],
                                      cwd=tree / "gimbal_mcu/tests/selfupdate", capture_output=True, text=True).stdout)
    (tree / "bundle/cases").write_text(" ".join(reversed(cases)))
    done = subprocess.run(["python3", "-m", "lb.submit", "--push", str(tree / "bundle"), "-n", "gsu-mutant-" + name.replace("_", "-"),
                           "--kind", "gimbal-selfupdate-mutant", "--group", GROUP, "--owner",
                           "AP_CameraGimbal", "--priority", "0", "--cpu", "4000", "--mem", "3000", "--timeout", "3h",
                           "--", "bash", "-c", command], cwd=Path.home() / "random_stuff/load_balancer",
                          capture_output=True, text=True)
    print(f"{name}: {'submitted' if done.returncode == 0 else (done.stdout + done.stderr)[-300:]}", flush=True)
    shutil.rmtree(tree)


if __name__ == "__main__":
    wanted = sys.argv[2:] or list(M)
    if wanted == ["list"]:
        sys.exit("\n".join(M))
    for mutation in wanted:
        try:
            one(sys.argv[1], mutation)
        except (AssertionError, subprocess.CalledProcessError) as error:
            print(f"{mutation}: not run: {str(error)[:200]}", flush=True)
