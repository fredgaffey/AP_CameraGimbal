"""Build the two files of a self-update release from the linked images. Offline only.

  gimbal_usb.bin   first stage, fresh journal and slot A, for the factory loader over USB
  A8GIMBAL.PKG     the same firmware for slots A and B, for the microSD card
  A8GIMBAL.TXT     the manifest that permits installing the package

python3 selfupdate_package.py BUILD_DIR OUT_DIR VERSION
python3 selfupdate_package.py layout     first and end address of both slot images, and of the window
"""
import hashlib
import struct
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from a8_loader_protocol import IMAGE_END  # noqa: E402

PAGE = 2048
STAGE, STAGE_SIZE = 0x08003800, 4 * PAGE
JOURNAL = 0x08005800
SLOTS_BASE = JOURNAL + 2 * PAGE
SLOT_SIZE = (IMAGE_END - SLOTS_BASE) // PAGE // 2 * PAGE     # the saved settings follow
SLOTS = (SLOTS_BASE, SLOTS_BASE + SLOT_SIZE)
IMAGE_MAX = SLOT_SIZE - PAGE
BOARD = 0x334D3841
NO_SLOT = 0xFF


def with_crc(data):
    return data + struct.pack("<I", zlib.crc32(data))


def check_image(image, slot):
    base = SLOTS[slot] + PAGE
    if not 0x204 <= len(image) <= IMAGE_MAX or len(image) % 4:
        raise ValueError(f"slot {slot}: bad image size {len(image)}")
    stack, *vectors = struct.unpack_from("<128I", image)
    if stack % 8 or not 0x20000400 <= stack <= 0x200107F0:
        raise ValueError(f"slot {slot}: bad stack pointer {stack:#x}")
    if any(not v & 1 or not base + 0x204 <= v < base + len(image) for v in vectors):
        raise ValueError(f"slot {slot}: a vector is outside the image, so it is linked elsewhere")
    if image[0x200:0x204] != bytes(4):
        raise ValueError(f"slot {slot}: carries the factory loader's marker")


def build_id(images):
    return hashlib.sha256(b"".join(images)).digest()[:8]


def slot_header(image, slot, build, version, **change):
    values = dict(magic=0x31544C53, board=BOARD, link=SLOTS[slot] + PAGE, size=len(image), interface=1,
                  sha=hashlib.sha256(image).digest()) | change
    name = version.encode("ascii")
    if len(name) > 19:
        raise ValueError("version is longer than 19 characters")
    return with_crc(struct.pack("<5I8s20s32s44x", values["magic"], values["board"], values["link"],
                                values["size"], values["interface"], build, name, values["sha"]))


def record(sequence=1, active=0, candidate=NO_SLOT, previous_ok=0, result=0, starts=0, crashes=0,
           unfinished=0, failures=0, rejected=bytes(8)):
    return with_crc(struct.pack("<II8B8sI", 0x314E524A, sequence, active, candidate, previous_ok, result,
                                starts, crashes, unfinished, failures, rejected, ~sequence & 0xFFFFFFFF))


def header_page(header, confirmed=0):
    """The first page of a slot. A confirmed image carries the journal sequence of that moment."""
    mark = struct.pack("<II", confirmed, ~confirmed & 0xFFFFFFFF) if confirmed else b""
    return (header + mark).ljust(PAGE, b"\xff")


def usb_image(stage, image, build, version):
    check_image(image, 0)
    if len(stage) > STAGE_SIZE or stage[0x200:0x204] != b"\x2e\x73\0\0":
        raise ValueError("bad first stage")
    return (stage.ljust(STAGE_SIZE, b"\xff") + record().ljust(2 * PAGE, b"\xff") +
            header_page(slot_header(image, 0, build, version), 1) + image)


def package(images, version):
    build = build_id(images)
    out = with_crc(struct.pack("<III", 0x31504741, BOARD, len(images)))
    for slot, image in enumerate(images):
        check_image(image, slot)
        out += slot_header(image, slot, build, version) + image
    return out


def manifest(data, name="A8GIMBAL.PKG"):
    return (f"format=1\nboard=siyi_a8\npackage={name}\n"
            f"sha256={hashlib.sha256(data).hexdigest()}\ninstall=yes\n")


def main(build_dir, out_dir, version):
    build_dir, out_dir = Path(build_dir), Path(out_dir)
    images = [(build_dir / name / "app.bin").read_bytes() for name in ("slot_a", "slot_b")]
    images = [image + b"\xff" * (-len(image) % 4) for image in images]
    out_dir.mkdir(parents=True, exist_ok=True)
    data = package(images, version)
    usb = usb_image((build_dir / "stage.bin").read_bytes(), images[0], build_id(images), version)
    (out_dir / "gimbal_usb.bin").write_bytes(usb)
    (out_dir / "A8GIMBAL.PKG").write_bytes(data)
    (out_dir / "A8GIMBAL.TXT").write_text(manifest(data))
    print(f"USB image {len(usb)} bytes, package {len(data)} bytes, build {build_id(images).hex()}")


if __name__ == "__main__":
    if sys.argv[1:] == ["layout"]:
        sys.exit(print(*[hex(base + n) for base in SLOTS for n in (PAGE, SLOT_SIZE)], hex(IMAGE_END)))
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
