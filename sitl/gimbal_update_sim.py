#!/usr/bin/env python3
"""The replacement gimbal MCU for SITL, with its two firmware slots.

It answers the update messages of gimbal_mcu/selfupdate/format.h like receiver.cpp and
stage.cpp do, by the rules in gimbal_mcu/docs/self-update.md. It is a model: the real code
is tested against the card updater in gimbal_mcu/tests/selfupdate.

--flash keeps the slots over a restart, which counts as a power cut. --control takes, besides
what gimbal_mcu_sim.py takes: update_silent_after (answer N more update requests, then none) and
update_block_ms (time taken by each block).
An image that contains NEVER-HEALTHY never becomes healthy.
"""
import hashlib
import json
import struct
import sys
import time
import zlib
from pathlib import Path

try:
    from . import gimbal_mcu_sim as base
except ImportError:
    import gimbal_mcu_sim as base

QUERY, BEGIN, DATA, FINISH, ACTIVATE, ABORT = range(1, 7)
(OK, BUSY, NOT_READY, MOTORS_ACTIVE, BAD_REQUEST, BAD_HEADER, ALREADY_RUNNING, REJECTED_BEFORE, NO_SESSION,
 WRONG_OFFSET, INCOMPLETE, CHECK_FAILED) = range(12)
LINK = (0x08007000, 0x08041800)
HEALTHY_S, TRIAL_S = 0.5, 3


def frame(kind, sequence, payload):
    body = struct.pack("<BBH", kind, sequence, len(payload)) + payload
    return b"\xe7\x5c" + body + struct.pack("<I", zlib.crc32(body))


class UpdatableGimbal(base.ReplacementGimbal):
    def __init__(self, direction, backend, args):
        super().__init__(direction, backend, args)
        self.flash_path = args.flash
        self.flash = json.loads(self.flash_path.read_text()) if self.flash_path.exists() else {
            "active": 0, "builds": ["00000000000000aa", ""], "versions": ["factory", ""], "bad": [False, False],
            "trial": False, "starts": 0, "rejected": "00" * 8, "erases": 0}
        self.start()

    def save(self):
        temporary = self.flash_path.with_suffix(".new")
        temporary.write_text(json.dumps(self.flash))
        temporary.replace(self.flash_path)

    def start(self):
        flash = self.flash
        if flash["trial"]:
            if flash["starts"] >= 3:
                self.fail_trial()
            else:
                flash["starts"] += 1
        self.save()
        self.up, self.session, self.boot_id = time.monotonic(), None, self.boot_id + 1 & 0xFFFFFFFF
        self.log(started=flash["builds"][flash["active"]], trial=flash["trial"])

    def fail_trial(self):
        flash = self.flash
        flash["rejected"] = flash["builds"][flash["active"]]
        flash.update(active=1 - flash["active"], trial=False, starts=0)

    def healthy(self):
        return time.monotonic() - self.up > HEALTHY_S and not self.flash["bad"][self.flash["active"]]

    def state(self):
        # The motors stay off while an image is on trial or is written.
        state = super().state()
        return "ready" if state == "active" and (self.flash["trial"] or self.session) else state

    def extra_frames(self, now):
        if self.flash["trial"] and time.monotonic() - self.up > TRIAL_S:
            if self.flash["starts"] >= 3:
                self.fail_trial()
            self.start()
        base.VERSION = self.flash["versions"][self.flash["active"]]
        return super().extra_frames(now)

    def handle_private(self, data):
        if data[:2] != b"\xe7\x5c":
            return super().handle_private(data)
        self.read_control()
        kind, sequence, size = struct.unpack_from("<BBH", data, 2)
        payload = data[6:6 + size]
        if len(data) != size + 10 or zlib.crc32(data[2:-4]) != struct.unpack("<I", data[-4:])[0]:
            return None
        left = self.control.get("update_silent_after")
        if left is not None:
            self.control["update_silent_after"] = left - 1
            if left <= 0:
                return None
        code = self.request(kind, payload)
        flash, session = self.flash, self.session
        status = struct.pack("<4BII8s8sBB2x20sI", code, flash["active"], flash["trial"], self.healthy(),
                             session["crc"] if session else 0, len(session["image"]) if session else 0,
                             bytes.fromhex(flash["builds"][flash["active"]]), bytes.fromhex(flash["rejected"]), 0, 1,
                             flash["versions"][flash["active"]].encode(), 0x51570001)
        if kind == ACTIVATE and code == OK:
            slot = 1 - flash["active"]
            flash["builds"][slot], flash["versions"][slot] = session["build"], session["version"]
            flash["bad"][slot] = b"NEVER-HEALTHY" in session["image"]
            flash.update(active=slot, trial=True, starts=0)
            self.start()
        return frame(kind | 0x80, sequence, status)

    def request(self, kind, payload):
        flash, session = self.flash, self.session
        if kind == QUERY:
            return OK
        if kind == ABORT:
            self.session = None
            return OK
        if kind == BEGIN:
            magic, board, link, size, _interface, build, version, digest = struct.unpack_from("<5I8s20s32s", payload)
            if magic != 0x31544C53 or board != 0x334D3841 or link != LINK[1 - flash["active"]] or size > 232 * 1024:
                return BAD_HEADER
            if build.hex() == flash["builds"][flash["active"]]:
                if flash["trial"] and self.healthy():
                    flash.update(trial=False, starts=0)
                    self.save()
                    self.log(confirmed=build.hex())
                return ALREADY_RUNNING
            if flash["trial"] or not self.healthy():
                return NOT_READY
            if base.ReplacementGimbal.state(self) == "active":
                return MOTORS_ACTIVE
            if build.hex() == flash["rejected"]:
                return REJECTED_BEFORE
            crc = struct.unpack("<I", payload[-4:])[0]
            if not session or session["crc"] != crc:
                flash["erases"] += 1
                flash["builds"][1 - flash["active"]] = ""
                self.save()
                self.session = {"crc": crc, "size": size, "build": build.hex(), "sha": digest, "image": b"",
                                "version": version.rstrip(b"\0").decode()}
                self.log(begin=build.hex())
            return OK
        if not session:
            return NO_SESSION
        if kind == DATA:
            crc, offset = struct.unpack_from("<II", payload)
            if crc != session["crc"]:
                return NO_SESSION
            if offset != len(session["image"]):
                return WRONG_OFFSET
            session["image"] += payload[8:]
            time.sleep(self.control.get("update_block_ms", 0) / 1000)
            return OK
        if len(session["image"]) != session["size"]:
            return INCOMPLETE
        return OK if hashlib.sha256(session["image"]).digest() == session["sha"] else CHECK_FAILED


def add_arguments(parser):
    base.add_arguments(parser)
    parser.add_argument("--flash", type=Path, required=True)


if __name__ == "__main__":
    sys.exit(base.stock.main(UpdatableGimbal, add_arguments))
