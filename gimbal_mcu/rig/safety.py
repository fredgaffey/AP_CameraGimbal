"""The computer's half of the safety rules. The gimbal checks its own half in bench_guard.h.

Any rule that trips stops the run, and only a person may clear one on real hardware (runner.permit).
"""
from collections import deque
from dataclasses import asdict, dataclass
import os
import select
import signal
import subprocess
import sys

import numpy as np

STABILISE = 0
SENSE_V = 3.3 / 4096
GIMBAL_STOPS = ("none", "supply", "current", "rate", "temperature", "joint", "run time", "silence", "not a number")


@dataclass
class Limits:
    """Starting values for the bench. Lower them once stock's own current and heat are known."""
    volts: float = 3.0              # of the 5 V that stock allows
    supply_min_v: float = 10.5
    supply_max_v: float = 13.5
    current: float = 0.45           # volts at the current input. Amperes are not known
    rate_dps: float = 200.0
    temperature_c: float = 60.0
    joint_min_deg: tuple = (-23.0, -45.0, -50.0)
    joint_max_deg: tuple = (23.0, 25.0, 50.0)
    run_s: float = 40.0
    silence_s: float = 0.25
    telemetry_s: float = 0.1
    video_s: float = 1.0
    heat_rise_c: float = 1.5        # within 5 s
    current_rise: float = 3.0       # mean of 2 s over the mean of the first 2 s, at least 0.05 V
    shake_dps: float = 8.0          # fast part of the turn rate over 0.25 s. SWEEP_SHAKE times that in a sweep
    settle_s: float = 4.0           # the start may shake and use more current

    def record(self):
        return asdict(self)


SWEEP_SHAKE = 8                     # a sweep may shake this much more


def shake(rates):
    """RMS in the last 250 ms of what is faster than about 25 Hz, on the worst axis. 250 samples x 3."""
    total = np.cumsum(np.vstack([np.zeros(3), rates]), 0)
    smooth = (total[40:] - total[:-40]) / 40
    return np.sqrt(((rates[20:20 + len(smooth)] - smooth) ** 2).mean(0)).max()


class Guard:
    """Feed it all telemetry. check() names the first rule that is broken, or returns None."""

    def __init__(self, limits, gains_id, neutral, skip=()):
        self.limits, self.gains_id, self.neutral, self.skip = limits, gains_id, neutral, skip
        self.heard = self.began = None
        self.first_tick = None
        self.found = []
        self.heat, self.load = deque(), deque()
        self.first_load = []
        self.fast, self.signal = deque(maxlen=250), deque(maxlen=250)
        self.seconds = 0.0

    def feed(self, now, headers, records):
        from .measure import COUNT_RAD
        limits, trip = self.limits, self.found.append
        for h, rows in zip(headers, records):
            self.heard = now
            if self.first_tick is None:
                self.first_tick = int(h["tick"])
            t = self.seconds = (int(h["tick"]) - self.first_tick) * 0.00025
            current = h["current"].max() * SENSE_V
            temperature = h["temperature_raw"] / 132.48 + 25
            rate = np.abs(rows["gyro"]).max() / 65.536
            joint = ((rows["count"][-1].astype(int) - self.neutral + 2048) % 4096 - 2048) * np.degrees(COUNT_RAD) * [-1, 1, 1]
            self.heat.append((t, temperature))
            while self.heat[0][0] < t - 5:
                self.heat.popleft()
            self.load.append(np.nan if rows["added_mv"].any() else current)   # a test signal is no fault
            if len(self.load) > 400:
                self.load.popleft()
            if h["stop"]:
                trip("gimbal: " + (GIMBAL_STOPS[h["stop"]] if h["stop"] < len(GIMBAL_STOPS) else "unknown"))
            if h["gains_id"] != self.gains_id:
                trip("gains")
            if not limits.supply_min_v <= h["supply_mv"] / 1000 <= limits.supply_max_v:
                trip("supply")
            if np.abs(rows["demand_mv"]).max() > limits.volts * 1000 + 2:
                trip("volts")
            if temperature > limits.temperature_c:
                trip("temperature")
            if temperature - self.heat[0][1] > limits.heat_rise_c:
                trip("heat rising")
            if rate > limits.rate_dps:
                trip("rate")
            if (joint < limits.joint_min_deg).any() or (joint > limits.joint_max_deg).any():
                trip("joint")
            if t > limits.run_s:
                trip("run time")
            self.fast.extend(rows["gyro"] / 65.536)
            self.signal.extend(rows["added_mv"])
            if t < limits.settle_s:
                continue
            if h["faults"] or h["state"] != STABILISE:
                trip("state")
            if current > limits.current:
                trip("current")
            if t < limits.settle_s + 2:
                self.first_load.append(self.load[-1])
            elif len(self.load) == 400:
                mean = np.mean(self.load)
                if mean > 0.05 and mean > limits.current_rise * np.nanmean(self.first_load):
                    trip("current rising")
            if len(self.fast) == 250:
                allowed = limits.shake_dps * (SWEEP_SHAKE if np.any(self.signal) else 1)
                if shake(np.array(self.fast)) > allowed:
                    trip("shaking")

    def check(self, now, video_age):
        if self.began is None:
            self.began = now
        since = now - (self.heard if self.heard is not None else self.began)
        if since > self.limits.telemetry_s + (0 if self.heard is not None else 1.0):
            self.found.append("telemetry lost")
        if video_age > self.limits.video_s:
            self.found.append("video lost")
        if now - self.began > self.limits.run_s + 2:
            self.found.append("run time")       # by this computer's clock, whatever the gimbal says
        return next((why for why in self.found if why not in self.skip), None)


class Dead_Man:
    """A second process that cuts the supply when this one ends badly, hangs, or asks for it.

    command is a list such as ["tools/plug", "off"]: a controllable socket or supply that does not go
    through the gimbal. The process keeps its own session, so Ctrl-C or a closed terminal do not end it.
    """
    def __init__(self, command, patience_s=1.0):
        self.child = None
        if command:
            self.child = subprocess.Popen([sys.executable, os.path.abspath(__file__), str(patience_s), *command],
                                          stdin=subprocess.PIPE, start_new_session=True)

    def alive(self):
        return self._tell(b"a")

    def cut(self):
        self._tell(b"x")

    def finish(self):
        """A good end: the supply stays on."""
        if self._tell(b"q"):
            self.child.wait(5)

    def _tell(self, word):
        if self.child is None:
            return False
        try:
            self.child.stdin.write(word)
            self.child.stdin.flush()
            return True
        except OSError:
            return False


def _watch(patience_s, command):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    while select.select([0], [], [], patience_s)[0]:
        words = os.read(0, 4096)
        if b"q" in words:
            return 0
        if not words or b"x" in words:
            break
    for _ in range(3):
        try:
            if subprocess.run(command, timeout=10).returncode == 0:
                return 1
        except (OSError, subprocess.TimeoutExpired):
            pass
    return 2


if __name__ == "__main__":
    sys.exit(_watch(float(sys.argv[1]), sys.argv[2:]))
