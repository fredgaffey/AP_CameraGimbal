#!/usr/bin/env python3
"""Take one rule at a time out of a copy of this checkout. The named case must then fail.

python3 sitl/gimbal_update_mutants.py COPY [name ...]
COPY is made if it does not exist, and is changed and rebuilt for each rule.
"""
import pathlib
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
CAMERA, WEB = "camera_app/src/protocol/gimbal_update.cpp", "web/APC_GimbalUpdate.h"
MUTANTS = {
    # name: file, text, replacement, case that must fail
    "upload_lock": (WEB, "if (lock.get() < 0 || flock(lock.get(), LOCK_EX | LOCK_NB) < 0) {", "if (lock.get() < 0) {", "two_browsers"),
    "csrf": (WEB, "if (!valid_csrf_header(request)) {", "if (false) {", "login_and_csrf"),
    "space": (WEB, "2 * (uint64_t)request->content_length + 1024U * 1024U", "1", "full_disk"),
    "cut_upload_kept": (WEB, "        (void)unlink(partial);\n        (void)unlink(complete);\n", "", "cut_upload"),
    "cut_upload_used": (WEB, "result = errno == ENOSPC ? -ENOSPC : -EBADMSG;", "result = 0;", "cut_upload"),
    "camera_upgrade": (WEB, "return update_exchange(packet) == -EALREADY;", "return update_exchange(packet) == 1;", "two_browsers"),
    "default_password": (WEB, 'check_password("admin", 5, "ardupilot", 9) == 1', "false", "login_and_csrf"),
    "armed": (CAMERA, "else if (view.vehicle == APCAM_VEHICLE_ARMED) packet.result = -EPERM;", "", "refusals"),
    "unknown": (CAMERA, "view.vehicle == APCAM_VEHICLE_UNKNOWN && !request.unknown_ok", "false", "refusals"),
    "silent_armed": ("camera_app/src/protocol/mavlink_server.cpp", "    if (server->vehicle_armed) return 2;\n",
                     "    if (server->vehicle_armed) return monotonic_ms() - server->vehicle_heartbeat_ms <= VEHICLE_HEARTBEAT_TIMEOUT_MS ? 2 : 0;\n", "refusals"),
    "silent_disarmed": ("camera_app/src/protocol/mavlink_server.cpp", "<= VEHICLE_HEARTBEAT_TIMEOUT_MS ? 1 : 0;", ">= 0 ? 1 : 0;", "refusals"),
    "motors": (CAMERA, "else if (view.motors) packet.result = -EBUSY;", "", "refusals"),
    "one_job": (CAMERA, "else if (view.phase != APCAM_UPDATE_IDLE || wanted) packet.result = -EALREADY;", "", "two_browsers"),
    "armed_in_transfer": (CAMERA, "return view.vehicle == APCAM_VEHICLE_DISARMED || ", "return true || ", "armed_during_transfer"),
    "pair_link": (CAMERA, 'if (fields["link"] != std::to_string(APCAM_GMCU_LAYOUT))', "if (false)", "mismatched_pair"),
    "camera_digest": (CAMERA, 'copy_part(fd, gimbal_at + gimbal_size, camera_size, CAMERA_PART) != fields["camera_sha256"]',
                      'copy_part(fd, gimbal_at + gimbal_size, camera_size, CAMERA_PART).empty()', "damaged_files"),
    "resume_sends": (CAMERA, "ask_only = !may_send;", "ask_only = false;", "power_cuts"),
    "left_files": (CAMERA, "if (!found) continue;", "continue;", "power_cuts"),
    "sick_goes_on": (CAMERA, 'so the gimbal went back.");\n            return;', 'so the gimbal went back.");\n            break;', "gimbal_half_fails"),
    "no_restore": (CAMERA, "if (from.empty() || ", "if (true || ", "camera_half_fails"),
    "camera_believed": (CAMERA, 'if (job["camera"] == camera_version()) {\n            finish(APCAM_UPDATE_DONE, "Both',
                        'if (true) {\n            finish(APCAM_UPDATE_DONE, "Both', "camera_half_fails"),
    "camera_file_kept": (CAMERA, '        (void)unlink((card() + "/" APCAM_UPDATE_CAMERA_FILE).c_str());\n', "", "camera_half_fails"),
    "job_files_kept": (CAMERA, "remove_file(file);\n    sync_directory", ";\n    sync_directory", "install_and_back"),
    "no_count": (CAMERA, "            count_update();\n", "", "install_and_back"),
    "no_previous": (CAMERA, "    std::string previous = before;", "    std::string previous;", "install_and_back"),
    "claims_to_know": (CAMERA, '!now.empty() && now == job["from"] ? APCAM_UPDATE_UNCHANGED : APCAM_UPDATE_UNCERTAIN', "APCAM_UPDATE_UNCHANGED", "silent_after_restart"),
    "joint_in_memory": (CAMERA, 'if (in_memory) return "a file', 'if (false) return "a file', "no_card"),
    "motors_in_trial": ("sitl/gimbal_update_sim.py", 'state == "active" and (self.flash["trial"] or self.session)', "False", "motors_stay_off"),
}


def run(copy, name):
    path, text, change, case = MUTANTS[name]
    target = copy / path
    original = target.read_text()
    if original.count(text) != 1:
        return f"FAIL {name}: the text occurs {original.count(text)} times"
    target.write_text(original.replace(text, change))
    try:
        # The same as gimbal-update-sitl, without its checks of Git submodules.
        out = copy / "build/a8-sitl-update"
        for part, options in (("camera_app", ["SITL_OBJDIR=build/a8-sitl-update", f"SITL_TARGET={out}/camera-app"]),
                              ("web", [f"SITL_TARGET={out}/a8-web", f"SITL_ROOT={out}/runtime", f"SITL_BIN_ROOT={out}", "SITL_WEB_BINARY=a8-web"])):
            build = subprocess.run(["make", "-C", part, "sitl", "CAMERA_BACKEND=a8", "GIMBAL_UPDATE=1", *options],
                                   cwd=copy, capture_output=True, text=True, check=False)
            if build.returncode:
                return f"FAIL {name}: does not build\n{build.stderr[-600:]}"
        test = subprocess.run([sys.executable, "-B", "sitl/test_gimbal_update.py", "--build", "build/a8-sitl-update", case],
                              cwd=copy, capture_output=True, text=True, check=False)
        output = test.stdout + test.stderr
        why = [line for line in output.splitlines() if "Error" in line and "BrokenPipe" not in line] or ["?"]
        return f"{'caught' if f'FAIL {case}' in output else 'MISSED'} {name} by {case}: {why[0][:110]}"
    finally:
        target.write_text(original)


def main():
    copy = pathlib.Path(sys.argv[1]).resolve()
    copy.mkdir(parents=True, exist_ok=True)
    subprocess.run(["rsync", "-a", "--exclude=/.git", "--exclude=/build/*selfupdate*", "--exclude=/build/gimbal-update-mutants", f"{HERE.parent}/", f"{copy}/"], check=True)
    results = []
    for name in sys.argv[2:] or MUTANTS:
        results.append(run(copy, name))
        print(results[-1], flush=True)
    return any(not line.startswith("caught") for line in results)


if __name__ == "__main__":
    sys.exit(main())
