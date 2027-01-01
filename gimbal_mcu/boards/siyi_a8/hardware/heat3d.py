#!/usr/bin/env python3
"""Heat equation on the shape model, in cubes, to check the lumped network.

Finite volumes: rho c dT/dt = div(k grad T) + q, air cooling on every outer face.
The network gives the same heat, the same film and the same joints, so that the only difference
is what a lump cannot show: heat spreading inside plates, walls and motors.

    heat3d.py            compare key cases at 1 mm
    heat3d.py --mm 0.5   the same, finer
"""
import argparse

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import LinearOperator, cg

from hardware import extent_mm, load
from network import AXES, ID, LINK, NODES, Network

STILL_AIR = 0.05  # W/(m K), closed spaces, with some circulation


class Grid:
    """k and heat capacity per cube, joints between two sets of cubes, film per outer face."""

    def __init__(self, solid, k, rho_c, label, size_m, joints=None):
        self.solid, self.size = solid, size_m
        self.index = -np.ones(solid.shape, int)
        self.index[solid] = np.arange(solid.sum())
        self.count, self.label = int(solid.sum()), label[solid]
        self.capacity = rho_c[solid] * size_m**3
        rows, cols, g = [], [], []
        self.faces = np.zeros(self.count)
        for axis in range(3):
            a = [slice(None)] * 3
            b = [slice(None)] * 3
            a[axis], b[axis] = slice(None, -1), slice(1, None)
            a, b = tuple(a), tuple(b)
            both = solid[a] & solid[b]
            i, j = self.index[a][both], self.index[b][both]
            face = size_m / (0.5 / k[a][both] + 0.5 / k[b][both])
            for (la, lb), total in (joints or {}).items():
                hit = ((self.label[i] == la) & (self.label[j] == lb)) | ((self.label[i] == lb) & (self.label[j] == la))
                if hit.any():
                    self.joint_faces = getattr(self, "joint_faces", {})
                    self.joint_faces.setdefault((la, lb), []).append((len(rows), hit))
            rows.append(i), cols.append(j), g.append(face)
            np.add.at(self.faces, self.index[a][solid[a] & ~solid[b]], 1)
            np.add.at(self.faces, self.index[b][solid[b] & ~solid[a]], 1)
        for pair, hits in getattr(self, "joint_faces", {}).items():
            n = sum(h.sum() for _, h in hits)
            for where, hit in hits:
                g[where][hit] = 1 / (1 / g[where][hit] + n / joints[pair])
        self.links = (np.concatenate(rows), np.concatenate(cols), np.concatenate(g))

    def couple(self, a, b, total):
        """Lumped path between two parts that do not touch."""
        i, j = np.flatnonzero(self.label == a), np.flatnonzero(self.label == b)
        n = max(len(i), len(j))
        i, j = i[np.arange(n) * len(i) // n], j[np.arange(n) * len(j) // n]
        self.links = tuple(np.concatenate(x) for x in zip(self.links, (i, j, np.full(n, total / n))))

    def matrix(self, film):
        """film in W/(m2 K) per cube. Returns K and the loss to air per cube."""
        i, j, g = self.links
        n = self.count
        loss = film * self.faces * self.size**2
        k = coo_matrix((np.concatenate([-g, -g, g, g]), (np.concatenate([i, j, i, j]), np.concatenate([j, i, i, j]))), (n, n)).tocsr()
        return k + diags(loss), loss


def solve(a, b, start=None):
    d = 1 / a.diagonal()
    x, info = cg(a, b, x0=start, rtol=1e-9, maxiter=20000, M=LinearOperator(a.shape, lambda v: d * v))
    if info:
        raise RuntimeError("no convergence")
    return x


def transient(grid, film, heat, start, air, dt, steps):
    """Backward Euler. Returns the last state and the relative error of the energy balance."""
    k, loss = grid.matrix(film)
    store = grid.capacity / dt
    a, t, put, lost = (k + diags(store)).tocsr(), start, 0.0, 0.0
    for _ in range(steps):
        t = solve(a, store * t + heat + loss * air, t)
        put += heat.sum() * dt
        lost += (loss * (t - air)).sum() * dt
    kept = (grid.capacity * (t - start)).sum()
    return t, abs(put - lost - kept) / max(abs(put), abs(lost), 1e-30)


def gimbal(hw, values, mm):
    """Cubes of the shape model. Closed or narrow spaces hold still air."""
    low, high = np.array([-32, -32, -4]), np.array([32, 32, 74])
    shape = tuple(np.round((high - low) / mm).astype(int))
    x, y, z = np.meshgrid(*(low[i] + (np.arange(shape[i]) + 0.5) * mm for i in range(3)), indexing="ij")
    label = -np.ones(shape, int)
    k, rho_c = np.full(shape, STILL_AIR), np.full(shape, 1.2 * 1005.0)
    ka, kc = float(values["material.k_arm_w_mk"][0]), float(values["material.k_camera_w_mk"][0])
    for p in hw.parts:
        d = [q - c for q, c in zip((x, y, z), p["centre"])]
        s, e = p["size"], extent_mm(p)
        if p["shape"] == "tube":
            a = "xyz".index(p["axis"])
            r = np.hypot(*(d[i] for i in range(3) if i != a))
            inside = (r >= s[0]) & (r < s[1]) & (np.abs(d[a]) < e[a])
        else:
            inside = np.logical_and.reduce([np.abs(d[i]) <= e[i] for i in range(3)])
            if p["shape"] == "shell":
                inside &= ~np.logical_and.reduce([np.abs(d[i]) < e[i] - s[3] for i in range(3)])
            if p["shape"] == "frame":
                inside &= ~((np.abs(d[0]) < s[3] / 2) & (np.abs(d[1]) < s[3] / 2))
        node, _, axis = p["node"].partition("_")
        name = {"winding": "hot_", "bearing": "stator_", "gap": "stator_"}.get(node, node + "_") + axis
        name = {"soc_": "video"}.get(name, name.rstrip("_"))
        m = hw.material(p["material"], k_arm=ka, k_camera=kc)
        conductivity = {"ARM": ka, "CAMERA": kc}.get(p["material"], m["k"])
        if node == "base" and p["material"] == "plastic":
            conductivity = float(values["material.k_base_w_mk"][0])
        if node == "gap":
            conductivity = float(values["motor.g_gap_w_k"][0]) * 0.001 / (2 * np.pi * 0.009 * 0.004)
        if node == "bearing":  # split between the stator and the far disc
            conductivity = float(values["motor.g_bearing_w_k"][0]) * 0.006 / (np.pi * 0.0025**2)
        label[inside], k[inside], rho_c[inside] = ID[name], conductivity, m["rho"] * m["c"]
    drawn = label >= 0
    r = int(round(2 / mm))
    ball = np.hypot(np.hypot(*np.ogrid[-r:r + 1, -r:r + 1, -r:r + 1][:2]), np.ogrid[-r:r + 1, -r:r + 1, -r:r + 1][2]) <= r
    solid = drawn | ndimage.binary_fill_holes(ndimage.binary_closing(drawn, ball))
    v = {n: float(a[0]) for n, a in values.items()}
    joints, g = {}, v["motor.r_winding_stator_k_w"]
    for a in AXES:
        joints[ID["hot_" + a], ID["stator_" + a]] = 1 / g
        joints[ID["stator_" + a], ID["bracket_" + a]] = v["motor.g_stator_bracket_w_k"]
        joints[ID["bracket_" + a], ID[LINK[a][0]]] = v["motor.g_mount_w_k"]
        joints[ID["bell_" + a], ID[LINK[a][1]]] = v["motor.g_mount_w_k"]
    joints[ID["video"], ID["base"]] = v["electronics.g_soc_base_w_k"]
    joints[ID["main"], ID["mcu"]] = v["electronics.g_mcu_board_w_k"]
    for a in AXES:
        joints[ID["main"], ID["driver_" + a]] = v["driver.g_board_w_k"]
    grid = Grid(solid, k, rho_c, label, mm / 1000, joints)
    for a, b, name in (("main", "base", "main_base"), ("main", "video", "main_video"), ("sensor", "camera", "sensor_camera"), ("imu", "sensor", "imu_sensor"), ("imu", "camera", "imu_camera")):
        grid.couple(ID[a], ID[b], v[f"electronics.g_{name}_w_k"])
    return grid


def compare(hw, volts, mm=1.0, seconds=None, air=25.0, **change):
    """Mean temperature of each part: network, cubes. Same heat and film in both."""
    values = hw.best()
    for name, x in change.items():
        values[name.replace("__", ".")] = np.array([float(x)])
    net = Network(hw, values)
    volts = np.array([volts], float)
    warm = net.steady([[0, 0, 0]], air)
    end = net.steady(volts, air)
    if seconds:
        for _, end, _ in net.run(warm, volts, air, [seconds]):
            pass
    grid = gimbal(hw, values, mm)
    here = np.array([[air]])
    film, power = net.film(end, here[0], np.zeros(1))[0], net.heat(end, volts, np.zeros(1), 0)[0]
    h, q = np.full(grid.count, film.mean()), np.zeros(grid.count)
    shared = {ID["hot_" + a]: ID["cool_" + a] for a in AXES}
    for node in range(len(NODES)):
        mine = grid.label == node
        if mine.any():
            h[mine] = film[node]
            q[mine] = (power[node] + (power[shared[node]] if node in shared else 0)) / mine.sum()
    k, loss = grid.matrix(h)
    if seconds:
        begin = solve(k, q * 0 + loss * air + np.where(np.isin(grid.label, list(shared)), 0, q))
        t, error = transient(grid, h, q, begin, air, seconds / 60, 60)
    else:
        t = solve(k, q + loss * air)
        error = abs((loss * (t - air)).sum() - q.sum()) / q.sum()
    rows = {}
    for node, name in enumerate(NODES):
        mine = grid.label == node
        if mine.any():
            lump = end[0, node]
            if node in shared:
                lump = end[0, node] / 3 + end[0, shared[node]] * 2 / 3
            rows[name.replace("hot_", "winding_")] = (lump, t[mine].mean(), t[mine].max())
    return rows, error


CASES = {
    "pitch 1.9 V, for ever": dict(volts=[0, 0, 1.9]),
    "pitch 5 V, for ever": dict(volts=[0, 0, 5]),
    "pitch 5 V, 174 s": dict(volts=[0, 0, 5], seconds=174),
    "pitch 5 V, for ever, plastic arms and camera": dict(volts=[0, 0, 5], material__k_arm_w_mk=0.25, material__k_camera_w_mk=0.25),
    "roll 5 V, for ever, plastic arms": dict(volts=[0, 5, 0], material__k_arm_w_mk=0.25),
}

if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--mm", type=float, default=1.0)
    a = a.parse_args()
    for title, case in CASES.items():
        rows, error = compare(load("siyi_a8"), mm=a.mm, **case)
        print(f"{title} (energy error {error:.1e})")
        for n in rows:
            if any(s in title and n.endswith(s) for s in ("pitch", "roll")) or n in ("base", "main", "arm_roll", "arm_yaw", "camera", "imu"):
                print(f"  {n:15s} network {rows[n][0]:6.1f}   cubes {rows[n][1]:6.1f}   hottest cube {rows[n][2]:6.1f}")
