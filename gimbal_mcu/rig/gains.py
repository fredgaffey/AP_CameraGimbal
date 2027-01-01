"""The gains that are tuned, their limits, and stability margins from the identified model."""
from dataclasses import dataclass, replace
import math

import numpy as np

from gimbal_mcu.tests import stabiliser_margins as margins

ORDER = ("roll", "pitch", "yaw")
ANGLE_LIMITS = (15.0, 90.0)         # rad/s per rad
RATE_LIMITS = (0.3, 12.0)           # volts per rad/s
GAIN_ROOM, PHASE_ROOM_DEG = 1.8, 20.0   # stock has 24 to 36 degrees on the plants tried here


@dataclass(frozen=True)
class Gains:
    angle: float
    rate: tuple                     # (kp, ki, kd) for roll, pitch, yaw

    def values(self):
        return [self.angle] + [x for axis in self.rate for x in axis]

    @staticmethod
    def of(values):
        v = [float(x) for x in values]
        return Gains(v[0], tuple(tuple(v[1 + 3 * i:4 + 3 * i]) for i in range(3)))

    def scaled(self, axis, factor):
        i = ORDER.index(axis)
        return replace(self, rate=tuple(tuple(g * factor for g in r) if k == i else r for k, r in enumerate(self.rate)))


_source = margins.gains()
STOCK = Gains(_source[1], tuple(_source[0][axis] for axis in ORDER))


@dataclass
class Model:
    """One joint: acceleration per volt, damping and delay, each with its 95 % half width for response."""
    response: float
    half_width: float
    damping: float
    delay_s: float

    def extra_ticks(self):
        """What the margin calculation must add to its own hold and winding lag."""
        return max(0.0, (self.delay_s - 0.5 / margins.HZ - 0.0002) * margins.HZ)


def room(gains, axis, model):
    """(factor up to instability, factor down to instability, phase margin) at the model's response."""
    kept = margins.gains_cache
    try:
        margins.gains_cache = (dict(zip(ORDER, gains.rate)), gains.angle)
        low, high = margins.window(axis, model.extra_ticks())
        phase = margins.phase_margin(model.response, axis, model.extra_ticks())
    finally:
        margins.gains_cache = kept
    if low is None or high is None or phase is None:
        return 0.0, 0.0, -180.0
    return high / model.response, model.response / low, phase


def refusal(gains, models):
    """Why these gains may not run, or None. The uncertainty of the model counts against them."""
    if not all(math.isfinite(x) for x in gains.values()):
        return "not a number"
    if not ANGLE_LIMITS[0] <= gains.angle <= ANGLE_LIMITS[1]:
        return "angle gain outside its limits"
    for axis, rate in zip(ORDER, gains.rate):
        if not RATE_LIMITS[0] <= rate[0] <= RATE_LIMITS[1] or not 0 <= rate[1] <= 0.1 * rate[0] or not 0 <= rate[2] <= 2 * rate[0]:
            return f"{axis} gain outside its limits"
        if models:
            model = models[axis]
            doubt = 1 + model.half_width / model.response
            up, down, phase = room(gains, axis, model)
            if up / doubt < GAIN_ROOM or down / doubt < GAIN_ROOM or phase < PHASE_ROOM_DEG:
                return f"{axis} too close to instability: gain up {up:.1f}, down {down:.1f}, phase {phase:.0f} deg"
    return None


def choose(models, shape=STOCK):
    """Gains from the model: each axis as strong as leaves a factor 2.5 up to instability."""
    gains = shape
    for axis in ORDER:
        up, _, _ = room(shape, axis, models[axis])
        factor = up / 2.5
        kp = shape.rate[ORDER.index(axis)][0]
        gains = gains.scaled(axis, float(np.clip(factor, RATE_LIMITS[0] / kp, RATE_LIMITS[1] / kp)))
    return gains
