"""The motions, what they ask of the gimbal, and how each is scored.

Every run starts alike: 4 s to settle, then a 3 s wiggle that ties the video's clock to the gimbal's,
then the motion itself from START.
"""
from dataclasses import dataclass, field

import numpy as np

from .gains import ORDER
from . import measure

SETTLE, WIGGLE, START = 4.0, 3.0, 7.5


@dataclass(frozen=True)
class Motion:
    name: str
    seconds: float
    rate: tuple = ()                # (from, to, pitch deg/s, yaw deg/s) after START
    goals: tuple = ()               # (at, pitch deg, yaw deg)
    signals: tuple = ()             # (at, axis, kind, volts, f0, f1, seconds)
    base: dict = field(default_factory=dict)    # axis: ((degrees, hz, phase), ...). Needs a machine or a hand
    score: str = "still"

    def length(self):
        return START + self.seconds

    def drive(self, request, t):
        """Fill the request for time t. request has the fields of the DRIVE message."""
        pitch = yaw = 0.0
        if SETTLE <= t < SETTLE + WIGGLE:
            w = t - SETTLE
            yaw, pitch = 25 * np.sin(2 * np.pi * w), 15 * np.sin(4 * np.pi * w / 3 * 2)
        t -= START
        for a, b, p, y in self.rate:
            if a <= t < b:
                pitch, yaw = p, y
        request.rate_rads[0], request.rate_rads[1] = np.radians(pitch), np.radians(yaw)
        for n, (at, p, y) in enumerate(self.goals, 1):
            if t >= at:
                request.goal_rad[0], request.goal_rad[1], request.goal_number = np.radians(p), np.radians(y), n
        for n, (at, axis, kind, volts, f0, f1, seconds) in enumerate(self.signals, 1):
            if t >= at and request.signal_number < n:
                request.signal_number, request.axis, request.kind = n, ORDER.index(axis), kind
                request.volts, request.f0, request.f1, request.seconds = volts, f0, f1, seconds
        return request


def knocks(volts, gap=0.6, order=("yaw", "pitch", "roll")):
    """Short pushes by the motors themselves. They need no moving base and repeat exactly."""
    return tuple((0.3 + gap * i, axis, 2, sign * volts, 1, 1, 0.06)
                 for i, (sign, axis) in enumerate((s, a) for s in (1, -1) for a in order))


def pan(speed, pitch=0.0, turn=0.5):
    """There and back twice, within +-12 degrees or so."""
    leg = min(1.5, 20 / abs(speed))
    rows, t = [], 0.2
    for k, sign in enumerate((turn, -1, 1, -turn)):
        length = leg * (0.5 if k in (0, 3) else 1.0)
        rows.append((t, t + length, pitch * np.sign(sign), speed * np.sign(sign)))
        t += length + 0.3
    return tuple(rows), t + 0.3


def _pan(name, speed, pitch=0.0):
    rows, seconds = pan(speed, pitch)
    return Motion(name, seconds, rate=rows, score="follow")


def sines(axis, volts):
    """One sine after the other up to 1 kHz. The gimbal itself works out the answer to each."""
    return Motion(f"sweep_{axis}", 20.0, signals=((0.3, axis, 3, volts, 0, 0, 20.0),), score="")


# A small quick sweep. The size of the sines follows from how much it shakes the camera.
SWEEP = {axis: Motion(f"sweep_{axis}", 5.0, signals=((0.3, axis, 1, 0.4, 2.0, 80.0, 4.0),), score="") for axis in ORDER}
TRAIN = {m.name: m for m in (
    Motion("hold", 5.0),
    Motion("knock", 4.5, signals=knocks(1.0)),
    _pan("pan_slow", 8.0),
    _pan("pan_fast", 40.0, 10.0),
)}
MOVING_TRAIN = {"base": Motion("base", 8.0, base={
    "roll": ((3, 0.7, 0), (0.6, 4.0, 1)), "pitch": ((4, 0.9, 2), (0.6, 5.5, 0)), "yaw": ((3, 0.5, 1), (0.5, 3.0, 2))})}
# Not looked at while tuning. Each is used for one decision, the last one.
HELD_BACK = {m.name: m for m in (
    Motion("final_knock", 4.5, signals=knocks(0.6, 0.7, ("roll", "yaw", "pitch"))),
    Motion("final_step", 5.0, goals=((0.2, -6, 8), (2.4, 4, -6)), score="follow"),
    _pan("final_pan", 24.0, -6.0),
)}
MOVING_HELD_BACK = {"final_base": Motion("final_base", 8.0, base={
    "roll": ((2, 1.1, 1), (0.5, 6.0, 0)), "pitch": ((3, 0.6, 0), (0.8, 3.5, 2)), "yaw": ((4, 0.8, 2), (0.4, 7.0, 1))})}
ALL = {m.name: m for group in (TRAIN, MOVING_TRAIN, HELD_BACK, MOVING_HELD_BACK, {m.name: m for m in SWEEP.values()})
       for m in group.values()}


def score(motion, fused, record, t0):
    """What a viewer would see as unsteady, in degrees: {} for a sweep, else score, drift and lag_ms.

    score    fast error, all axes together, smaller is better. Against standstill, or against the target that
             the gimbal reports. With a moving base it is per degree of base motion, so that two motions
             made by hand may be compared. This is the one place to change what "better" means.
    blur_dps turn rate error, which smears the picture, as in tests/bench_control.h
    drift    slow error, which the gains hardly change: the horizon and gyro estimate make it
    lag_ms   how far a pan runs behind its target. Steady lag is not in the score
    """
    if not motion.score:
        return {}
    use = fused.t - t0 >= START
    error, lag = measure.euler(fused.camera)[use], 0.0
    x = np.linspace(-1, 1, use.sum())
    slow = np.stack([np.ones_like(x), x, x ** 2, x ** 3], 1)
    if motion.score == "follow":
        target = record["target"][use] / 1e4
        speed = np.gradient(target, 0.001, axis=0)
        speed = np.stack([np.convolve(s, np.ones(21) / 21, "same") for s in speed.T], 1)
        error = error - target
        flat = error - slow @ np.linalg.lstsq(slow, error, rcond=None)[0]
        lag = -float((flat * speed).sum() / (speed ** 2).sum())
        error = error + lag * speed
    trend = slow @ np.linalg.lstsq(slow, error, rcond=None)[0]

    def size(x):
        return float(np.degrees(np.sqrt((x ** 2).sum(1).mean())))
    fast = size(error - trend)
    blur = size(np.diff(error, axis=0) * 1000)
    if motion.base:
        base = measure.euler(fused.base)[use]
        fast /= max(0.2, size(base - base.mean(0)))
    return dict(score=fast, blur_dps=blur, drift=size(trend - trend.mean(0)), lag_ms=lag * 1e3)
