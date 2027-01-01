"""Write the benchmark's ranges from a board's hardware file, for GIMBAL_BENCH_RANGES.

Usage: bench_ranges.py HARDWARE.toml OUTPUT
Uses what the file gives and leaves the rest to the generic ranges. Nothing here belongs to one board.
"""
import math
import sys
import tomllib


def ranges(hardware):
    value = hardware["value"]
    get = lambda group, name: (value.get(group, {}).get(name) or {})
    out = {}

    def put(name, low, high):
        if low is not None and high is not None and high > 0:
            out[name] = (max(low, high * 1e-3), high)

    kt = get("motor", "kt_nm_per_a")
    for axis in ("roll", "pitch", "yaw"):
        r = get("motor", f"r_{axis}_ohm")
        if kt and r:  # the corners of both ranges, so wider than any one motor
            put(f"torque_nm_per_v_{axis}", kt["low"] / r["high"], kt["high"] / r["low"])
            put(f"back_emf_nms_{axis}", kt["low"] ** 2 / r["high"], kt["high"] ** 2 / r["low"])
    for name, group, key, scale in (
            ("coulomb_nm", "mechanics", "friction_nm", 1), ("viscous_nms", "mechanics", "viscous_nms", 1),
            ("encoder_error_rad", "encoder", "inl_deg", math.pi / 180), ("encoder_noise_counts", "encoder", "noise_deg", 4096 / 360),
            ("gyro_noise_degs", "imu", "gyro_noise_dps_rthz", math.sqrt(2000)), ("accel_noise_g", "imu", "accel_noise_ug_rthz", 1e-6 * math.sqrt(2000)),
            ("camera_inertia", "mechanics", "camera_inertia_kgm2", 1), ("roll_frame_inertia", "mechanics", "roll_frame_inertia_kgm2", 1),
            ("yaw_frame_inertia", "mechanics", "yaw_frame_inertia_kgm2", 1), ("camera_moment_kgm", "mechanics", "camera_moment_kgm", 1)):
        entry = get(group, key)
        if entry:
            put(name, entry["low"] * scale, entry["high"] * scale)
    return out


if __name__ == "__main__":
    with open(sys.argv[1], "rb") as file:
        found = ranges(tomllib.load(file))
    with open(sys.argv[2], "w") as file:
        file.writelines(f"{name} {low:.6g} {high:.6g}\n" for name, (low, high) in found.items())
    print(f"{len(found)} ranges")
