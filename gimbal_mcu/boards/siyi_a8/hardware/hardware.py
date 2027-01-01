#!/usr/bin/env python3
"""Reads a board's hardware.toml. General code names a board and never holds its numbers.

    from hardware import load
    hw = load("siyi_a8")
    hw["motor.r_pitch_ohm"]      best value
    hw.sample(1000, seed=1)      dictionary of arrays within the bounds

--masses prints masses and inertias, --cpp a Sim::Plant_Config for sim/gimbal_plant.h.
"""
import argparse
import math
import sys
import tomllib
from pathlib import Path

import numpy as np

BOARDS = Path(__file__).resolve().parents[2]
KINDS = {"measured", "published", "derived", "guessed"}


def draw(entry, u):
    """Value at probability u."""
    low, mode, high, spread = entry["low"], entry["value"], entry["high"], entry["spread"]
    u = np.asarray(u, dtype=float)
    if spread == "fixed" or low == high:
        return np.full(u.shape, float(mode))
    if spread.startswith("choice:"):
        options = np.array([float(x) for x in spread[7:].split(",")])
        return options[np.minimum((u * len(options)).astype(int), len(options) - 1)]
    if spread == "log":
        low, mode, high = math.log(low), math.log(mode), math.log(high)
    cut = (mode - low) / (high - low)
    rising = low + np.sqrt(u * (high - low) * (mode - low))
    falling = high - np.sqrt((1 - u) * (high - low) * (high - mode))
    x = np.where(u < cut, rising, falling)
    return np.exp(x) if spread == "log" else x


class Hardware:
    def __init__(self, path):
        self.path = Path(path)
        with open(path, "rb") as f:
            self.data = tomllib.load(f)
        self.entries = {f"{s}.{k}": e for s, group in self.data["value"].items() for k, e in group.items()}
        self.parts = self.data["part"]
        for name, e in self.entries.items():
            if e["kind"] not in KINDS or not e["low"] <= e["value"] <= e["high"]:
                raise ValueError(f"{name}: unknown kind, or value outside its bounds")
            if e["kind"] != "measured" and not all(s in self.data["sources"] for s in e["source"].split("+")):
                raise ValueError(f"{name}: unknown source")
            if not e["unit"]:
                raise ValueError(f"{name}: no unit")

    def __getitem__(self, name):
        return self.entries[name]["value"]

    def best(self):
        return {n: np.array([float(e["value"])]) for n, e in self.entries.items()}

    def sample(self, count, seed=1):
        u = np.random.default_rng(seed).random((len(self.entries), count))
        return {n: draw(e, u[i]) for i, (n, e) in enumerate(self.entries.items())}

    def material(self, name, k_arm=None, k_camera=None):
        if name in ("ARM", "CAMERA"):
            k = (k_arm if name == "ARM" else k_camera) or self["material.k_arm_w_mk" if name == "ARM" else "material.k_camera_w_mk"]
            name = "alloy" if k > 10 else "plastic"
        return self.data["material"][name]


def load(board):
    return Hardware(BOARDS / board / "hardware" / "hardware.toml")


def volume_mm3(part):
    s = part["size"]
    if part["shape"] == "tube":
        return math.pi * (s[1] ** 2 - s[0] ** 2) * s[2]
    full = s[0] * s[1] * s[2]
    if part["shape"] == "shell":
        return full - math.prod(x - 2 * s[3] for x in s[:3])
    return full - (s[3] ** 2 * s[2] if part["shape"] == "frame" else 0)


def extent_mm(part):
    """Half sizes along x, y, z."""
    s = part["size"]
    if part["shape"] != "tube":
        return np.array(s[:3]) / 2
    half = [s[1]] * 3
    half["xyz".index(part["axis"])] = s[2] / 2
    return np.array(half)


def envelope_mm(hw):
    low = np.min([np.array(p["centre"]) - extent_mm(p) for p in hw.parts], axis=0)
    return np.max([np.array(p["centre"]) + extent_mm(p) for p in hw.parts], axis=0) - low


def mass_kg(hw, part, **k):
    return volume_mm3(part) * 1e-9 * hw.material(part["material"], **k)["rho"]


def node_masses_g(hw, **k):
    out = {}
    for p in hw.parts:
        out[p["node"]] = out.get(p["node"], 0) + 1000 * mass_kg(hw, p, **k)
    return out


LINKS = {  # what turns with each joint: the bell of its motor and everything further in
    "camera": ("camera", "sensor", "imu", "bell_pitch"),
    "roll": ("arm_roll", "bell_roll", "bracket_pitch", "stator_pitch", "winding_pitch", "bearing_pitch"),
    "yaw": ("arm_yaw", "bell_yaw", "bracket_roll", "stator_roll", "winding_roll", "bearing_roll"),
}


def link_inertia(hw, link):
    """Mass in kg, centre of mass in m and inertia in kg m2 about it. Each part as a solid block or tube."""
    parts = [p for p in hw.parts if p["node"] in LINKS[link]]
    m = np.array([mass_kg(hw, p) for p in parts])
    c = np.array([p["centre"] for p in parts]) / 1000
    com = m @ c / m.sum()
    inertia = np.zeros(3)
    for mass, centre, p in zip(m, c, parts):
        s = np.array(p["size"], float) / 1000
        if p["shape"] == "tube":
            a = "xyz".index(p["axis"])
            own = np.full(3, mass * (3 * (s[0] ** 2 + s[1] ** 2) + s[2] ** 2) / 12)
            own[a] = mass * (s[0] ** 2 + s[1] ** 2) / 2
        else:
            square = s[:3] ** 2
            own = mass * (square.sum() - square) / 12
            if p["shape"] == "shell":  # outer block minus inner block of the same density
                outer, inner = s[:3], s[:3] - 2 * s[3]
                rho = mass / (outer.prod() - inner.prod())
                own = rho * (outer.prod() * ((outer**2).sum() - outer**2) - inner.prod() * ((inner**2).sum() - inner**2)) / 12
        d2 = (centre - com) ** 2
        inertia += own + mass * (d2.sum() - d2)
    return m.sum(), com, inertia


def plant_config(hw):
    """Fields of Sim::Plant_Config that this file knows. Index order roll, pitch, yaw."""
    r = [hw[f"motor.r_{a}_ohm"] + hw["driver.r_bridge_ohm"] for a in ("roll", "pitch", "yaw")]
    kt = hw["motor.kt_nm_per_a"]
    mass, _, camera = link_inertia(hw, "camera")
    offset = hw["mechanics.camera_offset_mm"] / 1000
    return {
        "torque_nm_per_v": [kt / x for x in r],
        "back_emf_nms": [kt * kt / (1.5 * x) for x in r],
        "coulomb_nm": [hw["mechanics.friction_nm"]] * 3,
        "viscous_nms": [hw["mechanics.viscous_nms"]] * 3,
        "camera_inertia": list(camera),
        "roll_frame_inertia": list(link_inertia(hw, "roll")[2]),
        "yaw_frame_inertia": list(link_inertia(hw, "yaw")[2]),
        "camera_moment_kgm": [mass * offset * x for x in (0.3, 0.9, 0.3)],
        "winding_s": hw["motor.inductance_h"] / min(r),
        "gyro_noise_degs": hw["imu.gyro_noise_dps_rthz"] * math.sqrt(hw["imu.gyro_bandwidth_hz"]),
        "accel_noise_g": 1e-6 * hw["imu.accel_noise_ug_rthz"] * math.sqrt(hw["imu.gyro_bandwidth_hz"]),
    }


def cpp(hw):
    lines = [f"// Made by hardware.py --cpp from {hw.data['board']}/hardware/hardware.toml. Most values are guesses.",
             "#pragma once", '#include "sim/gimbal_plant.h"', "inline Sim::Plant_Config hardware_plant_config()", "{", "    Sim::Plant_Config c;"]
    for name, v in plant_config(hw).items():
        text = "{" + ", ".join(f"{x:.6g}" for x in v) + "}" if isinstance(v, list) else f"{v:.6g}"
        lines.append(f"    c.{name} = {text};")
    return "\n".join(lines + ["    return c;", "}", ""])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--board", default="siyi_a8")
    p.add_argument("--masses", action="store_true")
    p.add_argument("--cpp", action="store_true")
    a = p.parse_args()
    hw = load(a.board)
    if a.cpp:
        sys.stdout.write(cpp(hw))
    if a.masses:
        rest = hw.data["undrawn"]["mass_g"]["value"]
        for ka in (0.25, 100):
            for kc in (0.25, 100):
                total = sum(node_masses_g(hw, k_arm=ka, k_camera=kc).values()) + rest
                print(f"arms {'alloy' if ka > 10 else 'plastic'}, camera {'alloy' if kc > 10 else 'plastic'}: {total:.1f} g")
        print("size mm", envelope_mm(hw))
        for n, g in node_masses_g(hw).items():
            print(f"{n:16s}{g:7.2f} g")
        for link in LINKS:
            print(link, *link_inertia(hw, link))
