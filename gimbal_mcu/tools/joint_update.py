#!/usr/bin/env python3
"""Join a gimbal package and a camera firmware file into one update for both halves.

The camera installs the gimbal half first and the camera half only once the gimbal is
confirmed healthy. --camera-version is what the Status page will show as the camera's version
afterwards. If the camera starts with another one, the gimbal goes back.
"""
import argparse
import hashlib
import struct
import sys
import zlib
from pathlib import Path

HEAD = 1024
LINK = 1  # APCAM_GMCU_LAYOUT in include/apcam/gimbal_mcu_link.h


def check_package(data):
    magic, board, slots, crc = struct.unpack_from("<4I", data)
    if (magic, board, slots) != (0x31504741, 0x334D3841, 2) or crc != zlib.crc32(data[:12]):
        raise ValueError("this is not an A8 gimbal package")


def join(gimbal, camera, camera_version, **change):
    check_package(gimbal)
    if not camera or not camera_version or len(camera_version) > 47 or not camera_version.isprintable():
        raise ValueError("a camera firmware file and its version are needed")
    fields = {"board": "siyi_a8", "link": LINK, "camera_version": camera_version,
              "gimbal_size": len(gimbal), "gimbal_sha256": hashlib.sha256(gimbal).hexdigest(),
              "camera_size": len(camera), "camera_sha256": hashlib.sha256(camera).hexdigest()} | change
    head = "A8UPDATE 1\n" + "".join(f"{key}={value}\n" for key, value in fields.items())
    return head.encode("ascii").ljust(HEAD, b"\0") + gimbal + camera


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gimbal", type=Path, help="A8GIMBAL.PKG")
    parser.add_argument("camera", type=Path, help="camera firmware (.bin)")
    parser.add_argument("output", type=Path, help="for example release.a8up")
    parser.add_argument("--camera-version", required=True)
    args = parser.parse_args()
    try:
        args.output.write_bytes(join(args.gimbal.read_bytes(), args.camera.read_bytes(), args.camera_version))
    except (OSError, ValueError) as error:
        sys.exit(str(error))
