"""A camera that looks at the board from a simulated gimbal: distortion, rolling shutter, blur, noise,
lens offset and misalignment, dropped frames, a clock of its own and a delay that changes."""
from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from . import measure as m


def truth_lens(width=1920, height=1080):
    lens = m.Lens.nominal(width, height)
    k = width / 1920
    lens.matrix += np.array([[18 * k, 0, 9 * k], [0, 18 * k, -7 * k], [0, 0, 0]])
    lens.distortion = np.array([-0.24, 0.065, 0.0004, -0.0003, -0.008])
    lens.readout_s = 0.021
    return lens


@dataclass
class Camera:
    seed: int = 0
    lens: m.Lens = field(default_factory=truth_lens)
    distance_m: float = 0.65
    fps: float = 30.0
    exposure_s: float = 0.004
    offset_s: float = 0.137         # gimbal time = camera time + offset
    drift: float = 30e-6
    stamp_jitter_s: float = 0.0005
    arm_m: tuple = (0.0, 0.025, 0.004)  # lens from the pivot, gimbal axes
    board_tilt_deg: tuple = (1.2, -0.8, 0.5)
    drop: float = 0.02

    def __post_init__(self):
        self.random = np.random.default_rng(self.seed)
        self.tilt = Rot.from_euler("xyz", self.board_tilt_deg, degrees=True).as_matrix()
        self.skew = Rot.from_rotvec(np.radians(self.random.normal(0, 0.4, 3))).as_matrix()
        self.middle = np.array([m.COLUMNS, m.ROWS, 0]) * m.SQUARE_M / 2

    def view(self, turn):
        """Board to lens: rotation and translation for camera rotations n x 3 x 3 in gimbal axes."""
        c = m.LENS_TO_GIMBAL
        lens_to_world = turn @ self.skew @ c
        place = np.einsum("nij,j->ni", turn, np.array(self.arm_m))
        board_to_world = self.tilt @ c
        origin = np.array([0, self.distance_m, 0]) - board_to_world @ self.middle
        r = np.einsum("nji,jk->nik", lens_to_world, board_to_world)
        return r, np.einsum("nji,nj->ni", lens_to_world, origin - place)

    def corners(self, turning, when):
        """What the detector finds, without drawing. Noise as measured on drawn images."""
        points = m.board().getChessboardCorners().astype(float)
        row = np.full(len(points), 0.5)
        for _ in range(3):              # the row decides the time, and the time the row
            r, p = self.view(turning(when + (row - 0.5) * self.lens.readout_s))
            seen = np.einsum("nij,nj->ni", r, points) + p
            px = cv2.projectPoints(seen.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.lens.matrix,
                                   self.lens.distortion)[0].reshape(-1, 2)
            row = np.clip(px[:, 1] / self.lens.size[1], 0, 1)
        a, b = turning(np.array([when - self.exposure_s / 2, when + self.exposure_s / 2]))
        blur = Rot.from_matrix(a.T @ b).magnitude() * self.lens.matrix[0, 0]
        edge = 12
        keep = (seen[:, 2] > 0.05) & (px > edge).all(1) & (px < np.array(self.lens.size) - edge).all(1)
        keep &= np.hypot(seen[:, 0], seen[:, 1]) < 1.3 * np.maximum(seen[:, 2], 1e-6)
        if blur > 14:
            return None
        px = px + self.random.normal(0, 0.06 + 0.02 * blur, px.shape)
        return m.usable(m.Corners(np.flatnonzero(keep), px[keep]))

    def draw(self, turning, when, steps=5):
        """The image itself. Slow."""
        w, h = self.lens.size
        if not hasattr(self, "rays"):
            grid = np.stack(np.meshgrid(np.arange(w), np.arange(h)), -1).reshape(-1, 1, 2).astype(float)
            flat = cv2.undistortPointsIter(grid, self.lens.matrix, self.lens.distortion, None, None, (3, 40, 1e-9))
            self.rays = np.concatenate([flat.reshape(h, w, 2), np.ones((h, w, 1))], 2)
            self.scale = 4
            self.print = cv2.GaussianBlur(m.board_image(self.scale), (0, 0), 1.2)
        total = np.zeros((h, w), np.float32)
        rows = (np.arange(h) / h - 0.5) * self.lens.readout_s
        for part in (np.arange(steps) + 0.5) / steps - 0.5:
            r, p = self.view(turning(when + rows + part * self.exposure_s))
            way = np.einsum("nji,nkj->nki", r, self.rays)          # into board axes
            eye = -np.einsum("nji,nj->ni", r, p)[:, None]
            depth = -eye[..., 2] / np.where(np.abs(way[..., 2]) < 1e-6, 1e-6, way[..., 2])
            at = (eye + way * depth[..., None])[..., :2] * 1000 * self.scale
            at += m.SQUARE_M * 1000 * self.scale / 2 - 0.5
            at[depth < 0] = -1e6
            total += cv2.remap(self.print, at.astype(np.float32), None, cv2.INTER_LINEAR, borderValue=120)
        image = cv2.GaussianBlur(total / steps * 0.75 + 25, (0, 0), 0.7)
        return np.clip(image + self.random.normal(0, 2.5, image.shape), 0, 255).astype(np.uint8)

    def film(self, t, turns, draw=False, arrival=False):
        """(frame times on the camera's clock, corners per frame). turns is the truth at times t."""
        def turning(when):
            when = np.atleast_1d(when)
            i = np.clip(np.searchsorted(t, when) - 1, 0, len(t) - 2)
            part = Rot.from_matrix(np.einsum("nji,njk->nik", turns[i], turns[i + 1])).as_rotvec()
            share = ((when - t[i]) / (t[i + 1] - t[i]))[:, None]
            return turns[i] @ Rot.from_rotvec(part * share).as_matrix()
        times, found = [], []
        for when in np.arange(t[0] + 0.03, t[-1] - 0.03, 1 / self.fps):
            if self.random.random() < self.drop:
                continue
            stamp = (when - self.offset_s + self.drift * 0.0) * (1 - self.drift) + self.random.normal(0, self.stamp_jitter_s)
            if arrival:             # no capture time: the network's varying delay is in it
                stamp += 0.08 + self.random.exponential(0.02)
            corners = m.find_corners(self.draw(turning, when)) if draw else self.corners(turning, when)
            times.append(stamp)
            found.append(corners)
        return np.array(times), found

    def calibration_views(self, count=30, draw=False):
        """The owner holds the board at different places and tilts in front of a still camera."""
        views = []
        keep = self.tilt, self.distance_m, self.middle, self.drop
        still = np.repeat(np.eye(3)[None], 2, 0)
        for _ in range(count):
            self.tilt = Rot.from_euler("xyz", self.random.uniform(-38, 38, 3) * [1, .5, 1], degrees=True).as_matrix()
            self.distance_m = self.random.uniform(0.4, 0.8)
            self.middle = keep[2] + np.r_[self.random.uniform(-.18, .18, 2), 0]
            self.drop = 0
            views += self.film(np.array([0, 0.09]), still, draw)[1][:1]
        self.tilt, self.distance_m, self.middle, self.drop = keep
        return views
