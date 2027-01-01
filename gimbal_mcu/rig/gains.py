"""The settings that are tuned, and how close they come to instability on the measured axis.

The loops, the measured response and the margins are those of core/stabiliser.h and tools/tune_axis.h.
"""
import ctypes as ct
from dataclasses import dataclass, replace
import functools
import math
from pathlib import Path
import subprocess
import tempfile

import numpy as np

MCU = Path(__file__).resolve().parents[1]
ORDER = ("roll", "pitch", "yaw")
FIELDS = ("kp", "ki", "kd", "angle", "gyro_hz", "notch_hz")
LIMITS = dict(kp=(0.3, 16), ki=(0, 0.8), kd=(0, 32), angle=(15, 90), gyro_hz=(150, 700), notch_hz=(0, 700))
ROOM = 0.3      # least_margin() of tune_axis.h: distance from -1, also at 30 % less and 40 % more gain


@functools.lru_cache
def library():
    """The real control code, the simulated plant and the margin calculation."""
    folder = Path(tempfile.mkdtemp(prefix="gimbal-rig-"))
    target = folder / "rig.so"
    core = [p for p in (MCU / "core").glob("*.cpp") if p.stem in ("imu", "estimator", "kinematics", "profile")
            or p.stem in CORE]
    subprocess.run(["g++", "-std=gnu++17", "-O2", "-fPIC", "-shared", "-Wall", "-Wextra", "-o", target, *core,
                    MCU / "sim/gimbal_plant.cpp", MCU / "drivers/pc_link.cpp", MCU / "rig/rig_sim.cpp"], check=True)
    lib = ct.CDLL(str(target))
    target.unlink(), folder.rmdir()
    lib.rig_new.restype = ct.c_void_p
    lib.rig_free.argtypes = [ct.c_void_p]
    lib.rig_motors_on.argtypes = [ct.c_void_p]
    lib.rig_margin.restype = ct.c_double
    return lib


CORE = ("sensor_guard", "stabiliser", "vehicle_aid", "vehicle_sync", "foresight", "smooth_target")


@dataclass(frozen=True)
class Gains:
    improvements: int               # Gimbal::Improvement. 1, the settable loops, is always on
    loops: tuple                    # one Axis_Loop each for roll, pitch, yaw, in the order of FIELDS

    def values(self):
        return [float(self.improvements)] + [x for loop in self.loops for x in loop]

    @staticmethod
    def of(values):
        v = [float(x) for x in values]
        return Gains(int(v[0]), tuple(tuple(v[1 + 6 * i:7 + 6 * i]) for i in range(3)))

    def scaled(self, axis, factor):
        """The turn rate loop of one axis, stronger or weaker."""
        return self._with(axis, lambda l: tuple(x * factor for x in l[:3]) + l[3:])

    def angle_scaled(self, factor):
        gains = self
        for axis in ORDER:
            gains = gains._with(axis, lambda l: l[:3] + (l[3] * factor,) + l[4:])
        return gains

    def _with(self, axis, change):
        i = ORDER.index(axis)
        return replace(self, loops=tuple(change(l) if k == i else l for k, l in enumerate(self.loops)))


STOCK = Gains(1, ((4.0, 0.1, 1.0, 55.0, 300.0, 0.0), (2.0, 0.1, 2.8, 55.0, 300.0, 0.0), (4.0, 0.1, 1.0, 55.0, 300.0, 0.0)))


@dataclass
class Model:
    """Turn rate per volt as measured with one sine after the other: rows of hz, real, imaginary."""
    points: np.ndarray

    def response(self):
        """Joint acceleration per volt, in rad/s^2, where the axis is a plain inertia."""
        hz, real, imaginary = self.points.T
        return float(np.median((np.hypot(real, imaginary) * 2 * np.pi * hz)[(hz > 15) & (hz < 60)]))

    def _call(self, name, *more):
        flat = (ct.c_double * self.points.size)(*self.points.ravel())
        return getattr(library(), name)(flat, len(self.points), *more)

    def margin(self, loop):
        """Least distance from instability, 0 when unstable."""
        return self._call("rig_margin", (ct.c_float * 6)(*loop))

    def choose(self, stock):
        loop = (ct.c_float * 6)(*stock)
        self._call("rig_choose", loop)
        return tuple(float(f"{x:.6g}") for x in loop)      # undo the trip through 32 bits


def plain_axis(response, delay_s, damping=3.0):
    """The model of one stiff joint. For tests and for comparison."""
    hz = np.array([4 * 1.13 ** i for i in range(30)] + [156 * 1.035 ** i for i in range(54)])
    s = 2j * np.pi * hz
    h = response * np.exp(-s * delay_s) / (s + damping)
    return Model(np.stack([hz, h.real, h.imag], 1))


def refusal(gains, models):
    """Why these gains may not run, or None. Without models only the limits count."""
    if not all(math.isfinite(x) for x in gains.values()):
        return "not a number"
    if not gains.improvements & 1 or gains.improvements & ~15:
        return "unknown improvement"
    for axis, loop in zip(ORDER, gains.loops):
        for name, x in zip(FIELDS, loop):
            if not LIMITS[name][0] <= x <= LIMITS[name][1]:
                return f"{axis} {name} outside its limits"
        if models:
            margin = models[axis].margin(loop)
            if margin < ROOM:
                return f"{axis} too close to instability: {margin:.2f}, {ROOM} needed"
    return None


def choose(models):
    """Stock's loop where it is safe on the measured axis, else the steadiest safe one."""
    return Gains(STOCK.improvements, tuple(models[axis].choose(loop) for axis, loop in zip(ORDER, STOCK.loops)))
