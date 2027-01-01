"""Camera orientation from a printed board, put on the gimbal's clock and joined with its gyro.

Axes: "gimbal axes" are right, forward, up, as in core/. Lens axes are OpenCV's right, down, forward.
The board gives a slow truth that does not drift. The gyro gives the fast motion between frames.
"""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

LENS_TO_GIMBAL = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
COLUMNS, ROWS, SQUARE_M, MARKER_M = 14, 10, 0.040, 0.030   # fits A2 landscape
HFOV_DEG = 88.0         # include/apcam/target_a8.h. Nominal, across the full width
COUNT_RAD = 2 * np.pi / 4096


def board():
    """A checkerboard with markers in the white squares, so that a part of it is enough."""
    words = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    return cv2.aruco.CharucoBoard((COLUMNS, ROWS), SQUARE_M, MARKER_M, words)


def board_image(pixels_per_mm):
    """The board with a white edge of half a square."""
    square = round(SQUARE_M * 1000 * pixels_per_mm)
    return board().generateImage((square * (COLUMNS + 1), square * (ROWS + 1)), marginSize=square // 2)


@dataclass
class Lens:
    size: tuple                     # width, height
    matrix: np.ndarray
    distortion: np.ndarray
    readout_s: float = 0.0          # from the first row to the last
    rms_px: float = 0.0

    @staticmethod
    def nominal(width, height):
        f = width / 2 / np.tan(np.radians(HFOV_DEG / 2))
        return Lens((width, height), np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]]), np.zeros(5))


@dataclass
class Corners:
    ids: np.ndarray
    px: np.ndarray                  # n x 2


_detector = None


def find_corners(image):
    """Board corners in an image, or None when too few are seen."""
    global _detector
    if _detector is None:
        _detector = cv2.aruco.CharucoDetector(board())
        refine = _detector.getDetectorParameters()
        refine.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        _detector.setDetectorParameters(refine)
    px, ids, _, _ = _detector.detectBoard(image)
    return usable(Corners(ids.ravel(), px.reshape(-1, 2).astype(float))) if ids is not None else None


def usable(c):
    """At least 12 corners over three rows and columns. Fewer leave the tilt open."""
    if c is None or len(c.ids) < 12:
        return None
    if min(np.ptp(c.ids % (COLUMNS - 1)), np.ptp(c.ids // (COLUMNS - 1))) < 2:
        return None
    return c


def calibrate(views, size):
    """Lens from 20 or more views of a board held still at different tilts and places."""
    views = [v for v in views if v is not None]
    if len(views) < 10:
        raise ValueError(f"only {len(views)} usable views, 10 needed")
    points = board().getChessboardCorners()
    start = Lens.nominal(*size)
    rms, matrix, distortion, _, _, spread, _, _ = cv2.calibrateCameraExtended(
        [points[v.ids] for v in views], [v.px.astype(np.float32) for v in views], size, start.matrix.copy(),
        np.zeros(5), flags=cv2.CALIB_USE_INTRINSIC_GUESS)
    if rms > 0.5 or spread[0, 0] > 0.005 * matrix[0, 0]:
        raise ValueError(f"calibration too loose: {rms:.2f} px, focal length +- {spread[0, 0]:.1f} px")
    return Lens(size, matrix, distortion.ravel(), rms_px=rms)


@dataclass
class Pose:
    rotation: np.ndarray            # lens axes to board axes
    sigma_rad: float                # worst axis, one sigma, from the residuals
    rms_px: float


def pose(corners, lens, rate_rads=(0, 0, 0)):
    """Camera pose at the middle row. rate_rads is the camera's turn rate in lens axes.

    Each row is exposed at its own time, so each ray is first turned back to the middle row's time.
    """
    points = board().getChessboardCorners()[corners.ids].astype(float)
    flat = cv2.undistortPointsIter(corners.px.reshape(-1, 1, 2), lens.matrix, lens.distortion, None, None,
                                   (3, 50, 1e-12)).reshape(-1, 2)
    late = (corners.px[:, 1] / lens.size[1] - 0.5) * lens.readout_s
    rays = Rot.from_rotvec(np.outer(late, rate_rads)).apply(np.c_[flat, np.ones(len(flat))])
    flat = rays[:, :2] / rays[:, 2:]
    good, turn, move = cv2.solvePnP(points, flat, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE)
    if not good:
        return None
    turn, move = cv2.solvePnPRefineLM(points, flat, np.eye(3), None, turn, move)
    seen, slope = cv2.projectPoints(points, turn, move, np.eye(3), None)
    off = seen.reshape(-1, 2) - flat
    focal = lens.matrix[0, 0]
    noise = np.sqrt((off ** 2).sum() / (2 * len(off) - 6))
    if noise * focal > 2.0:
        return None                 # not this board, or an image too smeared to use
    spread = np.linalg.inv(slope[:, :6].T @ slope[:, :6]) * max(noise, 0.03 / focal) ** 2
    return Pose(cv2.Rodrigues(turn)[0].T, float(np.sqrt(np.linalg.eigvalsh(spread[:3, :3])[-1])), float(noise * focal))


def gyro_rads(record):
    """Raw sensor words to rad/s in gimbal axes, as core/imu.cpp maps them."""
    g = record["gyro"].astype(float)
    return np.radians(np.c_[g[:, 0], -g[:, 2], g[:, 1]] / 65.536)


def integrate(t, rate):
    """Rotation of the camera since the first sample, in gimbal axes."""
    steps = Rot.from_rotvec((rate[1:] + rate[:-1]) / 2 * np.diff(t)[:, None]).as_matrix()
    out = np.empty((len(t), 3, 3))
    out[0] = np.eye(3)
    for i, step in enumerate(steps):
        out[i + 1] = out[i] @ step
    return out


class Turning:
    """Gyro rotation at any time."""
    def __init__(self, t, rate):
        self.t, self.rate, self.turn = t, rate, integrate(t, rate)

    def at(self, when, bias=np.zeros(3)):
        i = np.clip(np.searchsorted(self.t, when) - 1, 0, len(self.t) - 2)
        part = Rot.from_rotvec((self.rate[i]) * (when - self.t[i])[:, None])
        return Rot.from_matrix(self.turn[i]) * part, self.rate[i] - bias


@dataclass
class Timing:
    offset_s: float                 # add to the frame's own time to get gimbal time
    drift: float                    # seconds per second, about `middle`
    middle: float
    mount: np.ndarray               # lens axes to gimbal axes, with the real misalignment
    bias: np.ndarray                # gyro, rad/s
    jitter_s: float                 # what is left from frame to frame
    offset_sigma_s: float

    def gimbal_time(self, frame_t):
        return frame_t + self.offset_s + self.drift * (frame_t - self.middle)


def align(frame_t, poses, t, rate, search_s=1.0):
    """Shift between the clocks, and the small angle between lens and gyro, from one wiggle.

    Raises ValueError when the motion is too small to tell.
    """
    turning = Turning(t, rate)
    cam = Rot.from_matrix(np.array([p.rotation for p in poses]))
    step = cam[:-1].inv() * cam[1:]
    gap = np.diff(frame_t)
    near = gap < 0.15
    speed = step.magnitude() / gap
    middle = float(np.mean(frame_t))
    smooth = np.convolve(np.linalg.norm(rate - np.median(rate, axis=0), axis=1), np.ones(33) / 33, "same")
    if np.ptp(smooth) < 0.1:
        raise ValueError("too little motion to align the clocks")
    centres = (frame_t[:-1] + frame_t[1:]) / 2
    shifts = np.arange(-search_s, search_s, 0.004)
    guess = t[0] - frame_t[0] if abs(t[0] - frame_t[0]) > 10 else 0.0
    misfit = [np.median(np.abs(np.interp(centres + guess + s, t, smooth) - speed)[near]) for s in shifts]
    first = guess + shifts[int(np.argmin(misfit))]
    base = Rot.from_matrix(LENS_TO_GIMBAL)
    sigma = np.array([p.sigma_rad for p in poses])
    weight = 1 / np.hypot(np.hypot(sigma[:-1], sigma[1:]), 2e-4)

    def residual(x, raw=False):
        when = frame_t + first + x[0] * 1e-2 + x[1] * 1e-4 * (frame_t - middle)
        turn, _ = turning.at(when)
        mount = Rot.from_rotvec(x[2:5]) * base
        gyro_step = turn[:-1].inv() * turn[1:]
        seen = mount * step * mount.inv()
        off = (gyro_step.inv() * seen).as_rotvec() + x[5:8] * gap[:, None]
        if raw:
            return off
        # Two crystals agree within about 100 ppm, a lens sits within a few degrees, a gyro rests within one a second.
        known = np.r_[x[1], x[2:5] / 0.035, x[5:8] / 0.017]
        return np.r_[((off * weight[:, None])[near] / 2).ravel(), known]
    fit = least_squares(residual, np.zeros(8), loss="soft_l1", x_scale=[1, 1, .01, .01, .01, .01, .01, .01])
    spread = np.linalg.pinv(fit.jac.T @ fit.jac)
    scale = max(1.0, 2 * fit.cost / max(1, len(fit.fun) - 8))
    sigma = float(np.sqrt(spread[0, 0] * scale)) * 1e-2
    if np.linalg.norm(fit.x[2:5]) > np.radians(8) or sigma > 0.004:
        raise ValueError(f"clock alignment failed: +- {sigma * 1e3:.1f} ms, lens {np.degrees(fit.x[2:5])}")
    when = frame_t + first + fit.x[0] * 1e-2 + fit.x[1] * 1e-4 * (frame_t - middle)
    timing = Timing(first + fit.x[0] * 1e-2, fit.x[1] * 1e-4, middle,
                    (Rot.from_rotvec(fit.x[2:5]) * base).as_matrix(), fit.x[5:8], 0.0, sigma)
    # Time error of each frame: what is left along the direction of motion, over the speed.
    _, speed3 = turning.at(when)
    mid = (speed3[:-1] + speed3[1:]) / 2
    fast = near & (np.linalg.norm(mid, axis=1) > 0.15)
    if fast.sum() > 10:
        left = (residual(fit.x, True) * mid).sum(1)[fast] / (mid ** 2).sum(1)[fast]
        timing.jitter_s = float(1.4826 * np.median(np.abs(left)) / np.sqrt(2))
    return timing


@dataclass
class Motion:
    t: np.ndarray
    camera: np.ndarray              # n x 3 x 3, gimbal axes to the board, as roll, pitch and yaw see it
    base: np.ndarray                # the same for the part the gimbal is bolted to
    sigma_rad: float                # of the slow part. Without errors of lens and board
    frames: int


def joints_rad(record, neutral):
    """Roll, pitch and yaw joint angles."""
    counts = (record["count"].astype(int) - np.asarray(neutral) + 2048) % 4096 - 2048
    return counts * COUNT_RAD * np.array([-1, 1, 1])


def fuse(frame_t, poses, timing, t, record, neutral, smooth_s=0.5):
    """Full-rate camera and base orientation. frame_t is in the frames' own time."""
    rate = gyro_rads(record) - timing.bias
    turning = Turning(t, rate)
    when = timing.gimbal_time(frame_t)
    inside = (when > t[0]) & (when < t[-1])
    when, used = when[inside], [p for p, ok in zip(poses, inside) if ok]
    if len(used) < 10:
        raise ValueError("too few frames with a board")
    turn, speed = turning.at(when)
    seen = Rot.from_matrix([LENS_TO_GIMBAL @ p.rotation @ timing.mount.T for p in used])
    sigma = np.hypot([p.sigma_rad for p in used], np.linalg.norm(speed, axis=1) * max(timing.jitter_s, 2e-4))
    gap = seen * turn.inv()
    mean = gap.mean(1 / sigma ** 2)
    off = (gap * mean.inv()).as_rotvec()
    grid = np.arange(t[0], t[-1] + 0.05, 0.05)
    line, spread = np.empty((len(grid), 3)), np.empty(len(grid))
    for i, g in enumerate(grid):        # local straight line, so a slow gyro drift is followed
        x = when - g
        w = np.exp(-0.5 * (x / smooth_s) ** 2) / sigma ** 2 + 1e-9
        s0, s1, s2 = w.sum(), (w * x).sum(), (w * x * x).sum()
        gain = w * (s2 - s1 * x) / (s0 * s2 - s1 * s1 + 1e-12)
        line[i], spread[i] = gain @ off, np.sqrt((gain ** 2 * sigma ** 2).sum())
    fix = Rot.from_rotvec(np.stack([np.interp(t, grid, line[:, i]) for i in range(3)], 1)) * mean
    camera = (fix * Rot.from_matrix(turning.turn)).as_matrix()
    joint = joints_rad(record, neutral)
    to_base = Rot.from_euler("ZYX", joint[:, [2, 0, 1]])
    return Motion(t, camera, (Rot.from_matrix(camera) * to_base.inv()).as_matrix(), float(np.median(spread)), len(used))


def level(motion, record):
    """The same motion seen from a level frame that looks along the base, and not from a crooked board.

    Up is where the accelerometer says it is on average, so an error of that sensor does not show.
    """
    accel = record["accel"].astype(float)
    force = np.einsum("nij,nj->ni", motion.camera, np.c_[accel[:, 0], -accel[:, 2], accel[:, 1]]).mean(0)
    up = force / np.linalg.norm(force)
    fix = Rot.from_rotvec(np.cross(up, [0, 0, 1])).as_matrix()     # small, or the board hangs wrong
    if up[2] < np.cos(np.radians(15)):
        raise ValueError("the board is more than 15 degrees from upright")
    ahead = (fix @ motion.base)[:, :, 1].mean(0)
    fix = Rot.from_euler("z", np.arctan2(ahead[0], ahead[1])).as_matrix() @ fix
    return Motion(motion.t, fix @ motion.camera, fix @ motion.base, motion.sigma_rad, motion.frames)


def fit_readout(frames, lens, rates, choices=np.arange(0, 0.034, 0.001)):
    """Time from first to last row, from frames taken while turning fast. Needs vertical spread."""
    def cost(readout):
        trial = Lens(lens.size, lens.matrix, lens.distortion, readout)
        found = [pose(c, trial, w) for c, w in zip(frames, rates)]
        return np.median([p.rms_px if p else 9.0 for p in found])
    costs = [cost(r) for r in choices]
    k = int(np.clip(np.argmin(costs), 1, len(choices) - 2))
    a, b, c = costs[k - 1], costs[k], costs[k + 1]
    return float(choices[k] + 0.5 * (a - c) / max(a - 2 * b + c, 1e-9) * (choices[1] - choices[0]))


def euler(matrices):
    """Roll, pitch, yaw as core/ defines them, in rad."""
    r = np.asarray(matrices)
    return np.stack([np.arcsin(np.clip(-r[:, 2, 0], -1, 1)), np.arctan2(r[:, 2, 1], r[:, 2, 2]),
                     np.unwrap(np.arctan2(r[:, 1, 0], r[:, 0, 0]))], 1)
