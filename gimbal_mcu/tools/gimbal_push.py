#!/usr/bin/env python3
"""Install gimbal firmware over the network, through the camera's web server.

  gimbal_push.py HOST push FILE      A8GIMBAL.PKG, or a .a8up file for both halves
  gimbal_push.py HOST dev            build the firmware of this checkout, push it and wait
  gimbal_push.py HOST back           go back to the previous gimbal firmware
  gimbal_push.py HOST status

Each waits until the result is known, then prints the running build and the time taken.
The password comes from A8_WEB_PASSWORD, or is asked for. HOST may include a port.
"""
import argparse
import base64
import getpass
import http.client
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.parse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ENDURANCE = 10000   # assumed erase cycles of one flash page, see docs/network-update.md
LOST = (OSError, http.client.HTTPException, ValueError)


class Refused(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class Camera:
    def __init__(self, host, password):
        self.host = host
        self.login = "Basic " + base64.b64encode(f"admin:{password}".encode()).decode()

    def request(self, method, path, body=None, headers=(), timeout=10):
        link = http.client.HTTPConnection(self.host, timeout=timeout)
        try:
            link.request(method, path, body, {"Authorization": self.login, "Accept": "application/json", **dict(headers)})
            reply = link.getresponse()
            text = reply.read()
        finally:
            link.close()
        if reply.status == 401:
            raise Refused("login", "The camera refused the password.")
        if reply.status == 404:
            raise Refused("absent", "This camera firmware is built without network updates.")
        data = json.loads(text)
        if data.get("ok") is False:
            raise Refused(data["error"], data["message"])
        return data

    def status(self):
        return self.request("GET", "/gimbal/update.json")

    def push(self, data, unknown=False):
        headers = {"Content-Type": "application/octet-stream", "X-CSRF-Token": self.status()["csrf"]}
        if unknown:
            headers["X-Vehicle-Unknown"] = "accept"
        return self.request("POST", "/gimbal/update", data, headers, timeout=120)["job"]

    def form(self, path, **fields):
        body = urllib.parse.urlencode({"csrf": self.status()["csrf"], **fields})
        return self.request("POST", path, body, {"Content-Type": "application/x-www-form-urlencoded"})

    def back(self, unknown=False):
        return self.form("/gimbal/update/rollback", **({"vehicle_unknown": "accept"} if unknown else {}))["job"]

    def wait(self, timeout=900, tell=lambda status: None):
        """Until the job has ended. A lost connection or a restart of the camera does not end it."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                status = self.status()
                if status["camera_running"]:
                    tell(status)
                    if status["phase"] == "idle":
                        return status
            except LOST:
                pass
            time.sleep(0.3)
        raise Refused("timeout", "The camera did not report a result in time. Look at its Gimbal update page.")


def build(version):
    """The package of this checkout."""
    out = ROOT / "build/siyi_a8_selfupdate"
    subprocess.run(["make", "-s", "-f", "gimbal_mcu/selfupdate/build.mk"], cwd=ROOT, check=True, stdout=sys.stderr)
    with tempfile.TemporaryDirectory() as release:
        subprocess.run([sys.executable, "-B", "gimbal_mcu/tools/selfupdate_package.py", out, release, version],
                       cwd=ROOT, check=True, stdout=sys.stderr)
        return (Path(release) / "A8GIMBAL.PKG").read_bytes()


def revision():
    text = subprocess.run(["git", "describe", "--always", "--dirty", "--abbrev=8", "--exclude=*"], cwd=ROOT, check=True,
                          capture_output=True, text=True).stdout.strip()
    return f"dev-{text}"[:19]


def describe(status):
    lines = [f"gimbal   {status['gimbal_version']} {status['gimbal_build'] or 'no answer'}",
             f"camera   {status['camera_version']}",
             f"earlier  {status['previous_build'] or 'none kept'}",
             f"vehicle  {status['vehicle']}",
             f"updates  {status['updates']} written from this card, of about {2 * ENDURANCE} that the flash allows"]
    if status["default_password"]:
        lines.append("WARNING  the camera still has the default password")
    if status["updates"] > ENDURANCE:
        lines.append("WARNING  more than half of the flash life may be used")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("host")
    parser.add_argument("action", choices=("push", "dev", "back", "status"))
    parser.add_argument("file", type=Path, nargs="?")
    parser.add_argument("--vehicle-unknown", action="store_true",
                        help="on the bench only: go on although the camera does not know whether the vehicle is armed")
    parser.add_argument("--motors-off", action="store_true", help="switch the gimbal motors off first")
    parser.add_argument("--json", action="store_true", help="print the final status as JSON")
    args = parser.parse_args()
    if (args.action == "push") != (args.file is not None):
        parser.error("push needs a file, the others take none")
    camera = Camera(args.host, os.environ.get("A8_WEB_PASSWORD") or getpass.getpass("Camera password: "))
    times, start = {}, time.monotonic()
    try:
        status = camera.status()
        if not status["camera_running"]:
            raise Refused("camera_unavailable", "The camera application does not answer.")
        if args.action != "status":
            data = args.file.read_bytes() if args.file else build(revision()) if args.action == "dev" else None
            times["build"], mark = time.monotonic() - start, time.monotonic()
            if args.motors_off:
                camera.form("/gimbal/motors-off")
                deadline = time.monotonic() + 3
                while camera.status()["motors_on"] and time.monotonic() < deadline:
                    time.sleep(0.1)
            if data is not None:
                camera.push(data, args.vehicle_unknown)
            else:
                camera.back(args.vehicle_unknown)
            times["upload"], mark = time.monotonic() - mark, time.monotonic()
            seen = []

            def tell(status):
                if status["phase"] not in seen:
                    seen.append(status["phase"])
                    if status["phase"] != "idle":
                        print(status["phase"], file=sys.stderr, flush=True)
            status = camera.wait(tell=tell)
            times["install"], times["total"] = time.monotonic() - mark, time.monotonic() - start
    except Refused as error:
        sys.exit(f"{error}")
    except LOST as error:
        sys.exit(f"No connection to the camera: {error}. If the upload was accepted, it goes on. Ask with 'status'.")
    if args.json:
        print(json.dumps({key: value for key, value in status.items() if key != "csrf"} | {"seconds": times}))
    else:
        if args.action != "status":
            print(status["message"])
        print(describe(status))
        if times:
            print("time     " + ", ".join(f"{name} {value:.1f} s" for name, value in times.items()))
    if args.action != "status" and status["outcome"] != "done":
        sys.exit(1)


if __name__ == "__main__":
    main()
