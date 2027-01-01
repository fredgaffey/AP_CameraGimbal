"""A simulated gimbal in front of a simulated camera, with the interface of hardware.Gimbal."""
import ctypes as ct
from dataclasses import dataclass, field

import numpy as np

from .camera_sim import Camera
from .gains import ORDER, library
from . import stream

NEUTRAL = (1330, 1611, 1080)


class Bench_Limits(ct.Structure):
    _fields_ = [("volts", ct.c_float), ("supply_min_v", ct.c_float), ("supply_max_v", ct.c_float),
                ("current", ct.c_float), ("rate_rads", ct.c_float), ("temperature_c", ct.c_float),
                ("joint_min_rad", ct.c_float * 3), ("joint_max_rad", ct.c_float * 3),
                ("run_ms", ct.c_uint32), ("silence_ms", ct.c_uint32)]


class Setup(ct.Structure):
    _fields_ = [("torque", ct.c_double * 3), ("inertia", ct.c_double), ("friction", ct.c_double),
                ("gyro_noise", ct.c_double), ("arm_hz", ct.c_double), ("gains", ct.c_float * 19),
                ("seed", ct.c_uint32),
                ("gains_id", ct.c_uint32), ("limits", Bench_Limits)]


class Drive(ct.Structure):
    _fields_ = [("rate_rads", ct.c_float * 2), ("goal_rad", ct.c_float * 2), ("goal_number", ct.c_uint32),
                ("signal_number", ct.c_uint32), ("axis", ct.c_int32), ("kind", ct.c_int32), ("volts", ct.c_float),
                ("f0", ct.c_float), ("f1", ct.c_float), ("seconds", ct.c_float)]


class Base(ct.Structure):
    _fields_ = [(name, ct.c_double * 4 * 3) for name in ("amplitude", "hz", "phase")]


class Fault(ct.Structure):
    _fields_ = [("supply_v", ct.c_double), ("extra_current", ct.c_double), ("heat_cps", ct.c_double),
                ("torque_gain", ct.c_double), ("push_nm", ct.c_double * 3), ("no_guard", ct.c_int32),
                ("count_shift", ct.c_int32), ("nan", ct.c_int32)]


def limits_struct(limits):
    return Bench_Limits(limits.volts, limits.supply_min_v, limits.supply_max_v, limits.current,
                        np.radians(limits.rate_dps), limits.temperature_c,
                        (ct.c_float * 3)(*np.radians(limits.joint_min_deg)),
                        (ct.c_float * 3)(*np.radians(limits.joint_max_deg)),
                        int(limits.run_s * 1000), int(limits.silence_s * 1000))


@dataclass
class Plant:
    """Invented, like sim/gimbal_plant.h. torque in Nm/V for roll, pitch, yaw."""
    torque: tuple = (3.0e-3, 3.0e-3, 3.0e-3)
    inertia: float = 1.0
    friction: float = 1.0
    gyro_noise: float = 0.08
    arm_hz: float = 0.0             # resonance between motor and camera, 0 for a stiff arm

    @staticmethod
    def random(seed):
        r = np.random.default_rng(seed)
        return Plant(tuple(3e-3 * r.uniform(0.6, 1.6, 3)), r.uniform(0.8, 1.3), r.uniform(0.4, 1.5), r.uniform(0.05, 0.12),
                     r.uniform(200, 450) if seed % 2 else 0.0)

    def response(self):
        """True joint acceleration per volt at neutral, rad/s^2, roll, pitch, yaw."""
        return np.array(self.torque) / (np.array([2.5e-5, 1.5e-5, 3.5e-5]) * self.inertia)


@dataclass
class Faults:
    """Each starts at `at` seconds. kind is one of those in exchange()."""
    kind: str = ""
    at: float = 8.0
    no_gimbal_guard: bool = False


class Sim_Gimbal:
    simulated = True
    firmware = "simulation"
    neutral = NEUTRAL

    def __init__(self, plant=None, camera=None, seed=0, fault=None, draw=False):
        self.plant, self.camera = plant or Plant(), camera or Camera(seed)
        self.seed, self.fault, self.draw = seed, fault or Faults(), draw
        self.session, self.runs, self.cut = None, 0, False

    def start(self, gains, limits, base):
        self.close()
        self.truth, self.ms, self.runs = [], 0, self.runs + 1
        identity = stream.gains_id(gains.values()) ^ (self.fault.kind == "wrong gains")
        setup = Setup(self.plant.torque, self.plant.inertia, self.plant.friction, self.plant.gyro_noise,
                      self.plant.arm_hz, (ct.c_float * 19)(*gains.values()),
                      self.seed * 1000 + self.runs, identity, limits_struct(limits))
        motion = Base()
        for i, axis in enumerate(ORDER):
            for k, (amplitude, hz, phase) in enumerate(base.get(axis, ())):
                motion.amplitude[i][k], motion.hz[i][k], motion.phase[i][k] = np.radians(amplitude), hz, phase
        self.session = library().rig_new(ct.byref(setup), ct.byref(motion))

    def now(self):
        return self.ms / 1000

    def exchange(self, drive, ms, heard=True):
        """Send the request, let ms pass, return the bytes that came back."""
        now, kind = self.now(), self.fault.kind if self.now() >= self.fault.at else ""
        f = Fault(12.0, 0, 0, 1, (ct.c_double * 3)(), self.fault.no_gimbal_guard, 0, 0)
        f.supply_v = {"supply low": 9.5, "supply high": 15}.get(kind, 12.0)
        f.extra_current = {"overcurrent": 0.8, "current creep": 0.02 * (now - self.fault.at)}.get(kind, 0)
        f.heat_cps = {"heating": 1.0, "hot": 200}.get(kind, 0)
        f.torque_gain = {"oscillation": 6.0}.get(kind, 1.0)
        f.nan = kind == "not a number"
        f.count_shift = 700 if kind == "joint" else 0
        if kind == "throw":
            f.push_nm[2] = 0.03
        out, truth, stop = ct.create_string_buffer(2000 + 210 * (ms // 5 + 1)), (ct.c_double * (6 * ms))(), ct.c_int()
        n = library().rig_run(ct.c_void_p(self.session), ms, ct.byref(drive), ct.byref(f), heard and kind != "cable",
                              out, truth, ct.byref(stop))
        self.ms += ms
        self.gimbal_stop = stop.value
        self.truth.append(np.frombuffer(truth, float).reshape(-1, 6).copy())
        return b"" if kind in ("telemetry", "cable") else out.raw[:n]

    def video_age(self):
        return max(0.03, self.now() - self.fault.at) if self.fault.kind == "video" and self.now() > self.fault.at else 0.03

    def motors_on(self):
        return bool(library().rig_motors_on(self.session))

    def motors_off(self):
        """DISARM. Nothing in the simulation can fail it but a cut cable."""
        limits = self.exchange(Drive(), 1, False)
        library().rig_free(self.session)
        self.session = None
        return limits

    def truth_motion(self):
        """Time, camera and base rotations. For tests only."""
        from scipy.spatial.transform import Rotation as Rot
        rows = np.concatenate(self.truth)
        turns = [Rot.from_euler("ZYX", rows[:, [k + 2, k, k + 1]]).as_matrix() for k in (0, 3)]
        return (np.arange(len(rows)) + 1) / 1000, *turns

    def video(self):
        """Frame times on the camera's clock, and what the detector saw in each."""
        t, camera, _ = self.truth_motion()
        return self.camera.film(t, camera, self.draw)

    def close(self):
        if self.session:
            library().rig_free(self.session)
            self.session = None
