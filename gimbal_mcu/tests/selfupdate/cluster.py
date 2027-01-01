"""Build here, then run scenarios, controls and the exhaustive sweeps on the compute cluster.

cluster.py BUNDLE_DIR [all | suite | sweeps | NAME ...]

Needs A8_MCU_IMAGE and the scheduler client in ~/random_stuff/load_balancer. Each job gets
only the builds it uses. The full controller image goes only to jobs that run stock code.
"""
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import rig
import run
from rig import ROOT

CLIENT = Path.home() / "random_stuff/load_balancer"
NEED_STOCK = {"usb_routes", "guard_page_across_stock", "second_transfer_before_restart", "loader_refuses_slot_image",
              "slot_image_has_loader_marker"}
LONG = {f"power_cuts_{n}" for n in range(1, 8)}      # left out of the mutation runs and their controls
# Mutation runs take the quick cases first. What survives them also gets these, with CASES=slow.
SLOW = set("""guard_page_across_stock updates_leave_saved_pages_alone two_senders block_rules checked_image_waits_for_the_request
    confirmed_image_can_be_updated sick_image_rolls_back late_status_is_not_believed abort_ends_a_checked_session
    deaf_image_rolls_back silent_gimbal power_cuts_0 last_attempt_result_is_true cuts_while_deciding_64 camera_restarts
    cuts_while_deciding_1 updates_from_card card_moved_to_a_second_gimbal_installs late_hang_is_not_confirmed_then_kept
    late_hang_falls_back cut_then_update updates_over_a_bad_link camera_cut_inside_a_block wrong_image_is_refused
    arming_after_finish_releases_the_gimbal""".split())


def mutation_cases(names):
    wanted = {"quick": lambda n: n not in SLOW, "slow": lambda n: n in SLOW, "all": lambda _: True}[
        os.environ.get("CASES", "all")]
    return [n for n in names if n not in NEED_STOCK and n not in LONG and wanted(n)]


COMMAND = ("tar -xJf build.tar.xz && python3 -m pip install -q --target pylib unicorn==2.1.4 && "
           "PYTHONPATH=pylib python3 -B gimbal_mcu/tests/selfupdate/run.py ")


def bundle(directory, names):
    shutil.rmtree(directory, ignore_errors=True)
    for path in ("selfupdate", "tests/selfupdate", "tools", "boards/siyi_a8/tests"):
        shutil.copytree(ROOT / "gimbal_mcu" / path, directory / "gimbal_mcu" / path,
                        ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy(ROOT / "gimbal_mcu/boards/siyi_a8/registers.h", directory / "gimbal_mcu/boards/siyi_a8")
    for context in {run.context_of(name).name for name in names}:
        source, target = run.WORK / context, directory / "build/selfupdate_test" / context
        target.mkdir(parents=True)
        if (source / "recorded.pickle").exists():
            shutil.copy(source / "recorded.pickle", target)
        if "guard_page_across_stock" in names and (source / "plain").exists():
            (target / "plain").mkdir()
            for name in ("app.bin", "names.json"):
                shutil.copy(source / "plain" / name, target / "plain")
        for image in source.glob("*/stage.bin"):
            build = image.parent
            (target / build.name).mkdir()
            shutil.copy(image, target / build.name)
            for slot in ("slot_a", "slot_b"):
                (target / build.name / slot).mkdir()
                shutil.copy(build / slot / "app.bin", target / build.name / slot)
                found = rig.board_model.symbols(build / slot / "app.elf")
                (target / build.name / slot / "names.json").write_text(json.dumps(
                    {key: found[key] for key in ("delay_us", "main_loop", "flash_erase", "settings_flash_save", "test_stuck", "motor_bench_permits",
                                                           "motor_bench_request", "motor_bench_deadline", "motor_bench_demand_v", "ticks") if key in found}))
    # The variants are nearly the same, so xz makes them small enough to push.
    subprocess.run(["tar", "-cJf", "build.tar.xz", "build"], cwd=directory, check=True)
    shutil.rmtree(directory / "build")
    stock = bool(NEED_STOCK & set(names))
    data = Path(os.environ["A8_MCU_IMAGE"]).read_bytes()
    (directory / "controller.bin").write_bytes(data if stock else data[:0x3800])


def submit(directory, name, group, cases):
    command = ("export SELFUPDATE_PREBUILT=1 A8_MCU_IMAGE=$PWD/controller.bin; " + COMMAND + " ".join(cases))
    subprocess.run([sys.executable, "-m", "lb.submit", "--push", str(directory), "-n", name, "--kind",
                    "gimbal-selfupdate", "--group", group, "--owner", "AP_CameraGimbal", "--priority", "0",
                    "--cpu", "4000", "--mem", "1000", "--timeout", "4h", "--", "bash", "-c", command],
                   cwd=CLIENT, check=True)


def chunks(names, count):
    return [names[i::count] for i in range(count) if names[i::count]]


def main(out, *wanted):
    wanted = wanted or ("all",)
    suite, sweeps = [*run.CONTROLS, *run.SCENARIOS], list(run.SWEEPS)
    names = {"all": suite + sweeps, "suite": suite, "sweeps": sweeps}.get(wanted[0], list(wanted))
    with ProcessPoolExecutor(max_workers=2) as pool:
        run.prepare_all(pool, names)
    stock = [n for n in names if n in NEED_STOCK]
    release = [n for n in names if n.startswith("release_")]
    controls = [n for n in names if n in run.CONTROLS and n not in stock]
    cuts = [n for n in names if n.startswith("sweep_")]
    rest = [n for n in names if n not in {*stock, *release, *controls, *cuts}]
    jobs = [("usb", stock)] * bool(stock) + [("real-times", release)] * bool(release)
    jobs += [(f"controls-{i}", part) for i, part in enumerate(chunks(controls, 4))]
    jobs += [(f"cases-{i}", part) for i, part in enumerate(chunks(rest, 4))]
    jobs += [(f"sweep-{i}", part) for i, part in enumerate(chunks(cuts, 8))]
    group = time.strftime("gimbal-selfupdate-%m%d-%H%M%S")
    for name, cases in jobs:
        directory = Path(out).resolve() / name
        bundle(directory, cases)
        submit(directory, "gimbal-selfupdate-" + name, group, cases)
    print(f"group {group}: {len(names)} cases in {len(jobs)} jobs")
    print(f"cd {CLIENT} && python3 -m lb.sched wait --group {group}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(*sys.argv[1:])
