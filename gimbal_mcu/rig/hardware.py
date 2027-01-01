"""The real gimbal and its real camera. NEVER TRIED ON HARDWARE.

Nothing here opens a device unless connect() is given ALLOW, which the command line only does for
`--real-hardware "I AM PRESENT"`. Today's firmware does not know requests 73 to 77, so start() refuses it.
"""
from pathlib import Path
import struct
import sys
import threading

import numpy as np

from . import measure, runner, sim, stream

ALLOW = "I AM PRESENT"
START, DRIVE, STOP = 0x74, 0x75, 0x76
TOOLS = Path(__file__).resolve().parents[1] / "tools"


class Video(threading.Thread):
    """Reads frames and keeps only the corners and the capture times that came with the stream."""

    def __init__(self, capture, clock):
        super().__init__(daemon=True)
        self.capture, self.clock = capture, clock
        self.times, self.found, self.last, self.going = [], [], clock(), True
        self.lock = threading.Lock()
        self.start()

    def run(self):
        import cv2
        while self.going:
            good, image = self.capture.read()
            if not good:
                return                      # video_age() grows, and the guard stops the run
            stamp, arrived = self.capture.get(cv2.CAP_PROP_POS_MSEC) / 1000, self.clock()
            corners = measure.find_corners(image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
            with self.lock:
                self.times.append(stamp)
                self.found.append(corners)
                self.last = arrived

    def take(self):
        with self.lock:
            out = np.array(self.times), list(self.found)
            self.times.clear(), self.found.clear()
        return out


class Gimbal:
    simulated = False

    def __init__(self, link, video, firmware, neutral, clock):
        self.link, self.camera, self.clock = link, video, clock
        self.firmware, self.neutral = firmware, tuple(neutral)
        self.pending = b""

    def start(self, gains, limits, base):
        if base:
            print("Move the base now, as the motion asks.")
        self.camera.take()
        wanted = stream.gains_id(gains.values())
        payload = struct.pack("<19f", *gains.values()) + bytes(sim.limits_struct(limits))
        self.link.write(self._frame(START, payload))
        data, end = b"", self.clock() + 1.0
        while self.clock() < end:
            data += self.link.read(0.05)
            for command, _, reply in self._frames(data):
                if command == START and len(reply) == 5 and reply[4] == 0 and struct.unpack("<I", reply[:4])[0] == wanted:
                    self.pending = data
                    return
        self.motors_off()
        raise runner.Refused("the gimbal did not take the gains and limits. Its firmware may lack the tuning requests")

    def now(self):
        return self.clock()

    def exchange(self, drive, ms):
        self.link.write(self._frame(DRIVE, bytes(drive)))
        data, self.pending = self.pending, b""
        end = self.clock() + ms / 1000
        while (left := end - self.clock()) > 0:
            data += self.link.read(left)
        return data

    def motors_off(self):
        """Asks five times for the answer. Without one the silence rule in the gimbal must do it."""
        data = b""
        for _ in range(5):
            self.link.write(self._frame(STOP, b""))
            end = self.clock() + 0.1
            while self.clock() < end:
                data += self.link.read(0.02)
                if any(command == STOP for command, _, _ in self._frames(data)):
                    return data
        raise runner.Stopped("the gimbal did not confirm that its motors are off. CUT THE POWER")

    def video_age(self):
        return self.clock() - self.camera.last

    def video(self):
        return self.camera.take()

    @staticmethod
    def _frame(command, payload):
        return _tools("a8_loader_protocol").build_frame(command, payload)

    @staticmethod
    def _frames(data):
        return _tools("a8_status").frames(data)


def _tools(name):
    if str(TOOLS) not in sys.path:
        sys.path.append(str(TOOLS))
    return __import__(name)


def connect(allow, url, neutral):
    """Opens the USB port and the video. The only function that touches devices."""
    if allow != ALLOW:
        raise runner.Refused(f'real hardware needs --real-hardware "{ALLOW}"')
    import cv2
    updater = _tools("a8_update")
    bus = _tools("a8_usb_serial").SystemBus()
    up = updater.Updater(bus, updater.Console())
    info = up.identify()
    if info.mode != "replacement":
        up.close()
        raise runner.Refused(f"found {info.mode} {info.version}, not our firmware")
    capture = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    if not capture.isOpened():
        up.close()
        raise runner.Refused("no video")
    status = _tools("a8_status")
    reply = up.link.ask(status.request(), status.COMMAND, lambda p: len(p) == status.LAYOUT.size)
    if reply is None:
        up.close()
        raise runner.Refused("the gimbal did not tell its build")
    return Gimbal(up.link.handle, Video(capture, bus.now), status.unpack(reply)["build_id"], neutral, bus.now)
