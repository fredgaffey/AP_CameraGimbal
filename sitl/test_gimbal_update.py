#!/usr/bin/env python3
"""Gimbal updates over the network, in SITL.

The real web server and camera app, with the gimbal of gimbal_update_sim.py. Each case starts
from empty storage. Build first with: make -f tools/dev.mk gimbal-update-sitl
"""
import argparse
import contextlib
import http.client
import json
import os
import pathlib
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "gimbal_mcu/tools")]
import joint_update  # noqa: E402
import selfupdate_package as release  # noqa: E402
from gimbal_push import Camera, Refused  # noqa: E402
from test_gimbal_mcu_web import Rig, autopilot_heartbeat, wait_for  # noqa: E402

FACTORY = "00000000000000aa"
INSTALL_NAME = "SIYI_4K_MINI_UpgradeSD.bin"


def package(version, text=b"", size=12000):
    images = []
    for base in release.SLOTS:
        vectors = struct.pack("<128I", 0x20010000, *[base + release.PAGE + 0x205] * 127)
        images.append((vectors + bytes(8) + version.encode() + text).ljust(size, b"\x5a"))
    data = release.package(images, version)
    return data, release.build_id(images).hex()


GOOD, GOOD_BUILD = package("good-1")
NEXT, NEXT_BUILD = package("next-2")
SICK, SICK_BUILD = package("sick-3", b"NEVER-HEALTHY")


def heartbeat(armed):
    frame = bytearray(autopilot_heartbeat()[:-2])
    frame[10 + 6] = 128 if armed else 0
    crc = 0xFFFF
    for byte in bytes(frame[1:]) + b"\x32":
        byte ^= crc & 0xFF
        byte = (byte ^ byte << 4) & 0xFF
        crc = crc >> 8 ^ byte << 8 ^ byte << 3 ^ byte >> 4
    return bytes(frame) + crc.to_bytes(2, "little")


class Bench(Rig):
    def __init__(self, build, work, card=True, room=False):
        super().__init__(build, work, True)
        self.flash = work / "flash.json"
        self.card, self.memory = self.runtime / "mnt", self.runtime / "run"
        self.store = (self.card if card else self.memory) / "gimbal-update"
        for parent in (self.card, self.memory):
            shutil.rmtree(parent / "gimbal-update", ignore_errors=True)
        (self.card / INSTALL_NAME).unlink(missing_ok=True)
        self.env.update(CAMERA_APP_UPDATE_CARD=str(self.card), CAMERA_APP_UPDATE_MEMORY=str(self.memory),
                        CAMERA_APP_UPDATE_VERSION="camera-1", CAMERA_APP_UPDATE_WAIT_MS="40")
        if room:
            self.env.update(FULL_DISK=str(work / "room"), LD_PRELOAD=str(build / "full_disk.so"))
        if not card:
            self.env["APCAM_UPDATE_NO_CARD"] = "1"
        self.vehicle, self.flying = None, True
        self.camera = Camera(f"127.0.0.1:{self.port}", "ardupilot")
        self.control(state="ready")
        self.thread = threading.Thread(target=self.autopilot, daemon=True)

    def autopilot(self):
        """Heartbeats while self.vehicle is 'armed' or 'disarmed'."""
        link = None
        while self.flying:
            try:
                if self.vehicle:
                    link = link or socket.create_connection(("127.0.0.1", self.mavlink_port), timeout=1)
                    link.sendall(heartbeat(self.vehicle == "armed"))
                    link.settimeout(0.01)
                    with contextlib.suppress(TimeoutError):
                        if not link.recv(65536):
                            raise ConnectionResetError
            except OSError:
                link = None
            time.sleep(0.05)

    def start(self, name):
        if name != "gimbal":
            return super().start(name)
        before = self.listening()
        command = [sys.executable, "-B", HERE / "gimbal_update_sim.py", "--port", self.gimbal_port, "--settings", self.settings,
                   "--journal", self.journal_path, "--control", self.control_path, "--flash", self.flash]
        with open(self.work / "gimbal.log", "a", encoding="utf-8") as log:
            self.processes[name] = subprocess.Popen([str(item) for item in command], env=self.env, stdout=log,
                                                    stderr=subprocess.STDOUT)
        return wait_for(lambda: self.listening() > before, "gimbal simulator did not start")

    def __enter__(self):
        super().__enter__()
        self.thread.start()
        self.fly("disarmed")
        self.camera.wait(40)
        return self

    def __exit__(self, *exception):
        self.flying = False
        super().__exit__(*exception)

    def fly(self, state):
        self.vehicle = state
        wait_for(lambda: self.ask()["vehicle"] == state, f"vehicle did not become {state}", 8)

    def ask(self):
        return self.camera.status()

    def cut(self, *names):
        """A power cut, then power again."""
        for name in names:
            process = self.processes.pop(name)
            process.send_signal(signal.SIGKILL)
            process.wait()
        for name in names:
            self.start(name)

    def install(self, data, timeout=60, **options):
        self.camera.push(data, **options)
        return self.camera.wait(timeout)

    def good(self, data):
        status = self.install(data)
        assert status["outcome"] == "done", status
        return status

    def refused(self, code, call, *args, **options):
        try:
            call(*args, **options)
        except Refused as error:
            assert error.code == code, (error.code, code)
            return
        raise AssertionError(f"not refused, expected {code}")

    def running(self):
        flash = json.loads(self.flash.read_text())
        return flash["builds"][flash["active"]], flash["trial"]

    def erases(self):
        return json.loads(self.flash.read_text())["erases"]

    def wait_phase(self, *phases):
        return wait_for(lambda: self.ask()["phase"] in phases and self.ask(), f"no phase {phases}", 15)

    def left(self):
        """Files of a job. None may be left once it has ended."""
        keep = {"known.txt", "updates.txt", "last.txt"}
        return {item.name for item in self.store.iterdir() if item.name not in keep and item.suffix != ".pkg"}


def test_install_and_back(bench):
    status = bench.install(GOOD)
    assert status["outcome"] == "done" and status["gimbal_build"] == GOOD_BUILD and not status["gimbal_trial"], status
    assert status["gimbal_version"] == "good-1" and status["updates"] == 1 and bench.running() == (GOOD_BUILD, False)
    assert bench.left() == set(), bench.left()
    assert bench.good(GOOD) and bench.erases() == 1, "the running package was written again"
    assert bench.ask()["updates"] == 1
    status = bench.install(NEXT)
    assert status["gimbal_build"] == NEXT_BUILD and status["previous_build"] == GOOD_BUILD, status
    bench.camera.back()
    status = bench.camera.wait(60)
    assert status["outcome"] == "done" and bench.running() == (GOOD_BUILD, False), status
    assert status["previous_build"] == NEXT_BUILD and status["updates"] == 3 == bench.erases(), status
    bench.cut("camera")
    status = bench.camera.wait(40)
    wait_for(lambda: bench.ask()["updates"] == 3, "the counter was lost")
    assert status["previous_build"] == NEXT_BUILD, status


def test_motors_stay_off(bench):
    bench.control(state="ready", update_block_ms=5)
    bench.camera.push(GOOD)
    bench.wait_phase("sending")
    wait_for(lambda: bench.ask()["percent"] > 5, "nothing was sent")
    bench.control()  # the motors would be on, but for the update
    bench.wait_phase("trial")
    seen = set()
    while bench.ask()["phase"] != "idle":
        seen.add((bench.status()["state"], bench.running()[1]))
    assert seen and all(state != "active" for state, trial in seen if trial), seen
    assert bench.running() == (GOOD_BUILD, False)


def test_refusals(bench):
    bench.fly("armed")
    bench.refused("armed", bench.camera.push, GOOD)
    bench.refused("armed", bench.camera.push, GOOD, unknown=True)
    bench.refused("armed", bench.camera.push, GOOD * 1000)  # the answer must survive a large upload
    bench.refused("armed", bench.camera.back)
    bench.vehicle = None
    time.sleep(6)
    bench.refused("armed", bench.camera.push, GOOD, unknown=True)  # last heard of as armed
    bench.fly("disarmed")
    bench.control()
    wait_for(lambda: bench.ask()["motors_on"], "motors did not start")
    bench.refused("motors", bench.camera.push, GOOD)
    bench.control(state="ready")
    wait_for(lambda: not bench.ask()["motors_on"], "motors did not stop")
    bench.vehicle = None
    wait_for(lambda: bench.ask()["vehicle"] == "unknown", "a silent vehicle stays disarmed", 8)
    bench.refused("vehicle_unknown", bench.camera.push, GOOD)
    assert bench.erases() == 0
    assert bench.install(GOOD, unknown=True)["outcome"] == "done"


def test_login_and_csrf(bench):
    assert bench.ask()["default_password"]
    bench.refused("login", Camera(bench.camera.host, "wrong").status)
    for path, kind, token in (("/gimbal/update", "application/octet-stream", {"X-CSRF-Token": "0" * 64}),
                              ("/gimbal/update/rollback", "application/x-www-form-urlencoded", {})):
        try:
            bench.camera.request("POST", path, b"csrf=00" if not token else GOOD, {"Content-Type": kind, **token})
        except (Refused, ValueError) as error:
            assert not isinstance(error, Refused) or error.code == "csrf", error
        else:
            raise AssertionError("accepted without the token")
    assert bench.erases() == 0 and bench.ask()["phase"] == "idle"
    link = http.client.HTTPConnection(bench.camera.host, timeout=5)
    for path in ("/gimbal/update", "/gimbal-update.js", "/"):
        link.request("GET", path, headers={"Authorization": bench.camera.login})
        reply = link.getresponse()
        text = reply.read()
        assert reply.status == 200 and b"update" in text, path
        link.close()
    password = bench.runtime / "app/web.pass"
    before = password.read_bytes()
    try:
        password.write_bytes(b"something else\n")
        assert not Camera(bench.camera.host, "something else").status()["default_password"]
    finally:
        password.write_bytes(before)


def open_upload(bench, data):
    link = socket.create_connection(("127.0.0.1", bench.port), timeout=5)
    link.sendall((f"POST /gimbal/update HTTP/1.1\r\nHost: x\r\nAuthorization: {bench.camera.login}\r\n"
                  f"Content-Type: application/octet-stream\r\nX-CSRF-Token: {bench.ask()['csrf']}\r\n"
                  f"Content-Length: {len(data)}\r\n\r\n").encode())
    return link


def answer(link):
    """The whole reply."""
    data = b""
    with contextlib.suppress(ConnectionResetError):
        while part := link.recv(4096):
            data += part
    return data


def test_cut_upload(bench):
    for sent in (0, 1, 5000, len(GOOD) - 1):
        link = open_upload(bench, GOOD)
        link.sendall(GOOD[:sent])
        wait_for((bench.store / "upload.tmp").exists, "upload did not begin")
        link.close()
        wait_for(lambda: bench.left() == set(), f"files were left after {sent} bytes: {bench.left()}")
    status = bench.ask()
    assert status["phase"] == "idle" and not status["job"] and bench.erases() == 0, status
    link = open_upload(bench, GOOD)
    link.sendall(GOOD[:5000])
    wait_for((bench.store / "upload.tmp").exists, "upload did not begin")
    bench.stop("camera")
    link.close()
    wait_for(lambda: bench.left() == set(), "the web server kept a cut upload")
    (bench.store / "upload.tmp").write_bytes(GOOD[:5000])  # a power cut leaves it
    bench.start("camera")
    bench.camera.wait(40)
    assert bench.left() == set() and bench.erases() == 0, bench.left()
    assert bench.good(GOOD)


def test_armed_during_upload(bench):
    link = open_upload(bench, GOOD)
    link.sendall(GOOD[:5000])
    wait_for((bench.store / "upload.tmp").exists, "upload did not begin")
    bench.fly("armed")
    link.sendall(GOOD[5000:])
    assert b'"armed"' in answer(link) and bench.left() == set() and bench.erases() == 0


def test_armed_during_transfer(bench):
    data, _ = package("long", size=200000)
    bench.control(state="ready", update_block_ms=2)
    bench.camera.push(data)
    bench.wait_phase("sending")
    wait_for(lambda: bench.ask()["percent"] > 8, "nothing was sent")
    bench.vehicle = "armed"
    status = bench.camera.wait(30)
    assert status["outcome"] == "unchanged" and "not disarmed" in status["message"], status
    assert bench.running() == (FACTORY, False)


def test_two_browsers(bench):
    link = open_upload(bench, GOOD)
    link.sendall(GOOD[:5000])
    wait_for((bench.store / "upload.tmp").exists, "upload did not begin")
    bench.refused("update_running", bench.camera.push, NEXT)
    link.sendall(GOOD[5000:])
    assert b'"ok":true' in answer(link)
    bench.refused("update_running", bench.camera.push, NEXT)
    bench.refused("update_running", bench.camera.back)
    other = http.client.HTTPConnection(bench.camera.host, timeout=5)
    other.request("POST", "/upgrade", b"camera", {
        "Authorization": bench.camera.login, "X-CSRF-Token": bench.ask()["csrf"],
        "Content-Type": "application/octet-stream", "X-Firmware-Name": INSTALL_NAME})
    assert other.getresponse().status == 409, "the camera upgrade ran during a gimbal update"
    assert bench.camera.wait(60)["gimbal_build"] == GOOD_BUILD


def test_damaged_files(bench):
    flipped = bytearray(GOOD)
    flipped[9000] ^= 1
    foreign = bytearray(GOOD)
    foreign[4] ^= 1
    joint = joint_update.join(GOOD, b"camera firmware", "camera-2")
    cases = {"flipped": bytes(flipped), "foreign": bytes(foreign), "short": GOOD[:-100], "long": GOOD + b"x",
             "text": b"not a package, but long enough", "tiny": b"x", "large": GOOD * 60, "joint short": joint[:-1],
             "joint camera": joint[:-1] + b"?", "joint gimbal": joint[:9000] + b"?" + joint[9001:],
             "joint board": joint_update.join(GOOD, b"camera", "camera-2", board="other")}
    for name, data in cases.items():
        status = bench.install(data)
        assert status["outcome"] == "unchanged" and bench.left() == set(), (name, status, bench.left())
        assert bench.erases() == 0 and not (bench.card / INSTALL_NAME).exists(), name
    assert bench.good(GOOD)


def test_never_healthy(bench):
    assert bench.good(GOOD)
    status = bench.install(SICK)
    assert status["outcome"] == "unchanged" and "went back" in status["message"], status
    assert bench.running() == (GOOD_BUILD, False) and status["gimbal_build"] == GOOD_BUILD, status
    assert bench.install(SICK)["outcome"] == "unchanged" and bench.erases() == 2, "a failed build was written again"
    assert bench.good(NEXT)


def test_gimbal_link_loss(bench):
    blocks = (12000 + 127) // 128
    for answered in (0, 1, 3, 10, 60, blocks, blocks + 1, blocks + 2):
        before = bench.running()[0]
        bench.control(state="ready", update_silent_after=answered)
        time.sleep(0.3)
        bench.camera.push(NEXT if before == GOOD_BUILD else GOOD)
        time.sleep(6)
        bench.control(state="ready")
        bench.camera.wait(60)
        status = wait_for(lambda: (now := bench.ask())["gimbal_answers"] and now, "the gimbal does not answer")
        build, trial = bench.running()
        assert not trial and status["gimbal_build"] == build, (answered, status)
        # Without an answer at the end it must not claim to know.
        known = {"unchanged": before, "done": build if build != before else None}
        assert status["outcome"] == "uncertain" or known[status["outcome"]] == build, (answered, status)
        assert status["outcome"] != "uncertain" or "no answer" in status["message"], (answered, status)
    assert bench.good(GOOD)


def test_silent_after_restart(bench):
    """The gimbal stops answering while it tests the image, and the camera restarts."""
    bench.camera.push(GOOD)
    bench.wait_phase("trial")
    bench.control(state="ready", update_silent_after=0)
    bench.cut("camera")
    status = bench.camera.wait(60)
    assert status["outcome"] == "uncertain" and "no answer" in status["message"], status


def test_power_cuts(bench):
    bench.control(state="ready", update_block_ms=4)
    for names in (("gimbal",), ("camera",), ("gimbal", "camera", "web")):
        for phase in ("checking", "sending", "trial"):
            before = bench.running()[0]
            data, build = package(f"{len(names)}{names[0][0]}-{phase}", size=60000)
            bench.camera.push(data)
            bench.wait_phase(phase, *({"checking": ("sending",)}.get(phase, ())))
            bench.cut(*names)
            status = bench.camera.wait(90)
            running, trial = bench.running()
            assert running in (before, build) and not trial and bench.left() == set(), (names, phase, status, bench.left())
            assert status["gimbal_build"] == running and (status["outcome"] == "done") == (running == build), (names, phase, status)
            if phase == "sending" and "camera" in names:
                assert running == before, (names, "sent again by itself after a restart", status)
            if phase == "trial":
                assert running == build, (names, status)
    assert bench.good(GOOD)


def joint(camera_version="camera-2", gimbal=GOOD, **change):
    return joint_update.join(gimbal, b"camera firmware " * 5000, camera_version, **change)


def boot_loader(bench, version):
    """What the camera's boot loader does at a restart. version None: the update fails."""
    wait_for((bench.store / "restart-requested").exists, "the camera did not restart", 30)
    assert bench.running() == (GOOD_BUILD, False), "the camera half came before a healthy gimbal"
    installed = bench.card / INSTALL_NAME
    assert installed.read_bytes() == b"camera firmware " * 5000
    if version:
        installed.unlink()
        bench.env["CAMERA_APP_UPDATE_VERSION"] = version
    (bench.store / "restart-requested").unlink()
    bench.cut("camera")


def test_both_halves(bench):
    bench.camera.push(joint())
    boot_loader(bench, "camera-2")
    status = bench.camera.wait(60)
    assert status["outcome"] == "done" and (status["gimbal_build"], status["camera_version"]) == (GOOD_BUILD, "camera-2"), status
    assert bench.left() == set()


def test_camera_half_fails(bench):
    assert bench.good(NEXT)
    bench.camera.push(joint())
    boot_loader(bench, None)
    status = bench.camera.wait(60)
    assert status["outcome"] == "unchanged" and "went back" in status["message"], status
    assert bench.running() == (NEXT_BUILD, False) and status["camera_version"] == "camera-1"
    assert NEXT_BUILD in status["message"] and "camera-1" in status["message"], status
    assert not (bench.card / INSTALL_NAME).exists() and bench.left() == set()


def test_camera_half_fails_without_earlier_package(bench):
    bench.camera.push(joint())
    boot_loader(bench, None)
    status = bench.camera.wait(60)
    assert status["outcome"] == "mixed" and GOOD_BUILD in status["message"] and "camera-1" in status["message"], status


def test_gimbal_half_fails(bench):
    status = bench.install(joint(gimbal=SICK))
    assert status["outcome"] == "unchanged" and bench.running() == (FACTORY, False), status
    assert not (bench.card / INSTALL_NAME).exists() and bench.left() == set()


def test_mismatched_pair(bench):
    status = bench.install(joint(link=2))
    assert status["outcome"] == "unchanged" and bench.erases() == 0, status


def test_power_cut_between_halves(bench):
    assert bench.good(NEXT)
    bench.camera.push(joint())
    wait_for((bench.store / "restart-requested").exists, "the camera did not restart", 30)
    bench.cut("gimbal", "camera", "web")  # the boot loader did not run
    time.sleep(1)
    bench.cut("gimbal", "camera")         # and again, while the gimbal goes back
    status = bench.camera.wait(90)
    assert bench.running() == (NEXT_BUILD, False) and status["outcome"] == "unchanged", status


def test_command(bench):
    def push(*args, code=0):
        run = subprocess.run([sys.executable, "-B", HERE.parent / "gimbal_mcu/tools/gimbal_push.py", bench.camera.host, *args],
                             env={**os.environ, "A8_WEB_PASSWORD": "ardupilot"}, capture_output=True, text=True, timeout=120)
        assert run.returncode == code, run
        return run.stdout + run.stderr
    good, sick = bench.work / "good.PKG", bench.work / "sick.PKG"
    good.write_bytes(GOOD)
    sick.write_bytes(SICK)
    bench.control()
    wait_for(lambda: bench.ask()["motors_on"], "motors did not start")
    assert "motors are on" in push("push", good, code=1)
    text = push("push", good, "--motors-off")
    assert GOOD_BUILD in text and "total" in text and "default password" in text and "1 written" in text, text
    assert "went back" in push("push", sick, "--motors-off", code=1)
    assert "no earlier" in push("back", "--motors-off", code=1)
    assert GOOD_BUILD in push("status")


def test_no_card(bench):
    assert bench.ask()["storage"] == "memory"
    assert bench.good(GOOD) and not (bench.card / "gimbal-update").exists()
    status = bench.install(joint(gimbal=NEXT))
    assert status["outcome"] == "unchanged" and "needs a card" in status["message"], status


def test_full_disk(bench):
    """Full before, during and after the upload. full_disk.c gives the room that is left."""
    room = bench.work / "room"
    assert bench.good(NEXT)
    for left in (0, 5000, 2 * len(GOOD)):
        room.write_text(str(left))
        bench.refused("full", bench.camera.push, GOOD)
    enough = 2 * len(GOOD) + 1024 * 1024 + 8192
    for left in (4000, len(GOOD), len(GOOD) + 4000, 2 * len(GOOD) + 100, 2 * len(GOOD) + 300, 2 * len(GOOD) + 600,
                 2 * len(GOOD) + 1000):
        before, erases = bench.running()[0], bench.erases()
        room.write_text(str(enough))
        data = NEXT if before == GOOD_BUILD else GOOD
        link = open_upload(bench, data)
        link.sendall(data[:3000])
        wait_for((bench.store / "upload.tmp").exists, "upload did not begin")
        wait_for(lambda: int(room.read_text() or enough) < enough, "nothing was written")
        room.write_text(str(left))
        link.sendall(data[3000:])
        reply = answer(link)
        status = bench.camera.wait(60)
        build, trial = bench.running()
        assert not trial and bench.left() == set(), (left, status, bench.left())
        assert build == before or bench.erases() == erases + 1
        if b'"ok":true' in reply:
            assert (status["outcome"] == "done") == (build != before), (left, reply, status)
        else:
            assert b'"full"' in reply and build == before, (left, reply)
        room.unlink()
    assert bench.good(NEXT) and bench.good(GOOD)


CASES = {name[5:]: case for name, case in globals().items() if name.startswith("test_")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=pathlib.Path, required=True)
    parser.add_argument("cases", nargs="*", help=" ".join(CASES))
    args = parser.parse_args()
    args.build = args.build.resolve()
    subprocess.run(["cc", "-shared", "-fPIC", "-O1", "-o", args.build / "full_disk.so", HERE / "full_disk.c", "-ldl"], check=True)
    failed = []
    for name in args.cases or CASES:
        started = time.monotonic()
        with tempfile.TemporaryDirectory(prefix="gimbal-update-") as work:
            try:
                with Bench(args.build, pathlib.Path(work), card=name != "no_card", room=name == "full_disk") as bench:
                    CASES[name](bench)
                result = "ok  "
            except Exception:  # every case is reported
                result = "FAIL"
                failed.append(name)
                traceback.print_exc()
                for log in ("camera", "gimbal"):
                    with contextlib.suppress(OSError):
                        print(f"--- {log}\n" + "\n".join((pathlib.Path(work) / f"{log}.log").read_text().splitlines()[-12:]))
        print(f"{result} {name} {time.monotonic() - started:.0f} s", flush=True)
    print(f"{len(args.cases or CASES) - len(failed)} passed, {len(failed)} failed {' '.join(failed)}")
    return bool(failed)


if __name__ == "__main__":
    sys.exit(main())
