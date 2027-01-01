"""Write the benchmark's ranges from a board's hardware definition, for GIMBAL_BENCH_RANGES.

Usage: bench_ranges.py BOARD_HARDWARE_FOLDER OUTPUT      needs numpy
Draws the board's uncertain values 500 times and keeps the range that 96 % of the mechanisms fall in.
Everything the definition does not know keeps the benchmark's generic range. Nothing here belongs to one board.
"""
import math
import sys

WARM_UP_K = 9  # how far the gyro's temperature still moves after its offset was taken
AXES = ("roll", "pitch", "yaw")


def ranges(folder):
    sys.path.insert(0, folder)
    import hardware
    hw = hardware.Hardware(f"{folder}/hardware.toml")
    seen = {}
    drawn = hw.sample(500)
    for n in range(500):
        for name, entry in hw.entries.items():
            entry["value"] = float(drawn[name][n])
        for name, value in hardware.plant_config(hw).items():
            for i, v in enumerate(value if isinstance(value, list) else [value]):
                seen.setdefault(f"{name}_{AXES[i]}" if isinstance(value, list) else name, []).append(v)
    # Two flaws that a plant model has no field for in the definition.
    if "encoder.inl_deg" in hw.entries:
        seen["encoder_error_rad"] = [math.radians(v) for v in drawn["encoder.inl_deg"]]
    if "imu.gyro_tempco_dps_k" in hw.entries:
        seen["gyro_bias_degs"] = [WARM_UP_K * v for v in drawn["imu.gyro_tempco_dps_k"]]
    return {name: (sorted(v)[10], sorted(v)[-11]) for name, v in seen.items()}


if __name__ == "__main__":
    found = ranges(sys.argv[1])
    with open(sys.argv[2], "w") as file:
        file.writelines(f"{name} {low:.6g} {high:.6g}\n" for name, (low, high) in found.items())
    print(f"{len(found)} ranges")
