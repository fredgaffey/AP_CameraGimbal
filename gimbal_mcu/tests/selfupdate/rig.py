"""One simulated gimbal: original loader, first stage and application on shared flash.

Extends the board model in boards/siyi_a8/tests/machine.py. Every reset goes through the
original loader. Every flash operation is logged, so the flash content after a power cut at
any operation can be rebuilt without running the update again.
"""
import ctypes
import hashlib
import os
import struct
import subprocess
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "gimbal_mcu/boards/siyi_a8/tests"), str(ROOT / "gimbal_mcu/tools")]

from unicorn.arm_const import (UC_ARM_REG_FAULTMASK, UC_ARM_REG_IPSR, UC_ARM_REG_LR, UC_ARM_REG_PC,  # noqa: E402
                               UC_ARM_REG_R0, UC_ARM_REG_SP, UC_ARM_REG_XPSR)

import machine as board_model
import usb_machine  # noqa: E402
import selfupdate_package as pack  # noqa: E402
from machine import APP, FLASH, LOADER_LOOP, READY, SETTINGS, STATE  # noqa: E402

PAGE = 2048
JOURNAL = pack.JOURNAL
SLOTS = pack.SLOTS
SLOT_END = [base + pack.SLOT_SIZE for base in SLOTS]
STAGE_END = JOURNAL
HANDOFF = 0x200104C0
BUILD = Path(os.environ.get("SELFUPDATE_BUILD", ROOT / "build/siyi_a8_selfupdate"))


class Build:
    """Linked images of one source tree."""

    def __init__(self, directory, version="0.1"):
        directory = Path(directory)
        self.directory = directory
        self.stage = (directory / "stage.bin").read_bytes()
        self.images, self.names = [], []
        for name in ("slot_a", "slot_b"):
            image = (directory / name / "app.bin").read_bytes()
            self.images.append(image + b"\xff" * (-len(image) % 4))
            cache = directory / name / "names.json"
            self.names.append(names_of(directory / name / "app.elf", cache))
        for image, names in zip(self.images, self.names):
            Rig.known[hashlib.sha256(image).digest()] = names
        self.version = version
        self.id = pack.build_id(self.images)
        self.headers = [pack.slot_header(image, slot, self.id, version)
                        for slot, image in enumerate(self.images)]

    def usb(self):
        return pack.usb_image(self.stage, self.images[0], self.id, self.version)

    def package(self):
        return pack.package(self.images, self.version)

    def slot_bytes(self, slot, confirmed=0):
        return pack.header_page(self.headers[slot], confirmed) + self.images[slot]


def names_of(elf, cache):
    import json
    if cache.exists() and (not elf.exists() or cache.stat().st_mtime >= elf.stat().st_mtime):
        return json.loads(cache.read_text())
    names = board_model.symbols(elf)
    cache.write_text(json.dumps(names))
    return names


def loader_bytes():
    """The original loader only. A8_LOADER may name a file with just its 14 KiB."""
    path = os.environ.get("A8_LOADER") or os.environ["A8_MCU_IMAGE"]
    return Path(path).read_bytes()[:0x3800]


def installed(build, journal=None):
    """Flash right after a USB install of the build."""
    image = board_model.flash_image(build.usb(), loader_bytes(), marks=[0x69123456, board_model.READY])
    if journal is not None:
        put(image, JOURNAL, journal.ljust(2 * PAGE, b"\xff"))
    return image


def put(image, address, data):
    image[address - FLASH:address - FLASH + len(data)] = data


def page_hash(flash):
    """What no update may change: loader, first stage, spare page, guard page, saved pages.

    The application keeps settings in two more pages. See _may_change()."""
    parts = ((FLASH, STAGE_END), (SLOT_END[1], SETTINGS), (SETTINGS + 2 * PAGE, STATE))
    return hashlib.sha256(b"".join(flash[a - FLASH:b - FLASH] for a, b in parts)).hexdigest()


def journal_records(flash):
    found = []
    for i in range(2 * PAGE // 32):
        raw = bytes(flash[JOURNAL - FLASH + 32 * i:JOURNAL - FLASH + 32 * i + 32])
        if raw[:4] == b"JRN1" and zlib.crc32(raw[:28]) == struct.unpack_from("<I", raw, 28)[0]:
            fields = struct.unpack("<II8B8sII", raw)
            found.append(dict(zip(("sequence", "active", "candidate", "previous_ok", "result", "starts",
                                   "crashes", "unfinished", "failures"), fields[1:10]), rejected=fields[10]))
    return sorted(found, key=lambda r: r["sequence"])


class Rig(usb_machine.UsbMachine):       # with USB, or the driver would restart once a second
    known = {}      # SHA-256 of an image -> its symbol addresses

    def __init__(self, flash, seed=1):
        self.log = []           # ("erase", page) or ("write", address, value)
        self.launches = []      # (slot, on trial)
        self.causes = []
        self.where = None
        self.start_flash = bytes(flash)
        super().__init__(flash, {"delay_us": 0}, seed)

    # Code addresses follow the images that are in flash at each reset.
    def _wfi(self):
        self.entries, self.sleeps, self.delays, self.slot_names = {}, set(), set(), [None, None]
        for slot, base in enumerate(SLOTS):
            size = struct.unpack_from("<I", self.flash, base - FLASH + 12)[0]
            image = self.flash[base + PAGE - FLASH:base + PAGE - FLASH + (size if size <= pack.IMAGE_MAX else 0)]
            entry = struct.unpack_from("<I", self.flash, base + PAGE + 4 - FLASH)[0] & ~1
            self.entries[entry] = slot
            names = self.known.get(hashlib.sha256(image).digest())
            if names:
                self.slot_names[slot] = names
                self.delays.add(names.get("delay_us", 0))
                start = names.get("main_loop", APP)
                code = self.flash[start - FLASH:start - FLASH + 0x600]
                self.sleeps |= {start + i for i in range(0, len(code), 2) if code[i:i + 2] == b"\x30\xbf"}
        self._wfi_cache = []
        return [a for a in (*self.entries, *self.sleeps, *self.delays) if FLASH <= a < FLASH + 0x80000]

    def _code(self, u, pc, size, _):
        if pc in self.entries:
            slot = self.entries[pc]
            if self.launched_at == self.time:
                return          # resumed after decide()
            self.launched_at = self.time
            self.launches.append((slot, bool(self.r32(HANDOFF + 8))))
            self.names = {"delay_us": 0} | (self.slot_names[slot] or {})
            self.where = "AB"[slot]
            if self.stop_at_launch:
                u.emu_stop()
        elif pc in self.delays:
            self.time += u.reg_read(UC_ARM_REG_R0)
            u.reg_write(UC_ARM_REG_PC, u.reg_read(UC_ARM_REG_LR))
        elif pc in self.sleeps:
            self.asleep = True
            u.reg_write(UC_ARM_REG_PC, pc + 2 | 1)
            u.emu_stop()
        elif pc in self.hooks_at:
            self.hooks_at[pc](self)

    def refuse(self, _kind, _address):
        """Tests replace this to make single flash operations fail."""
        return False

    def symbol(self, name):
        """Address in the image that runs."""
        return self.slot_names["AB".index(self.where)][name]

    unit = 1                # stands for the processor's unique ID

    def reset(self, power_loss=False, watchdog_s=5.0):
        super().reset(power_loss, watchdog_s)
        self.w32(0x1FFFF7F0, self.unit)

    stop_at_launch = False
    launched_at = None

    def _dispatch(self):
        if self.uc.reg_read(UC_ARM_REG_FAULTMASK) & 1:
            return False
        # SysTick has one pending bit. Ticks that fall inside a flash stall are lost.
        if self.next_tick is not None and self.time > self.next_tick:
            period = self._tick_us()
            self.next_tick += (self.time - self.next_tick) // period * period
        return super()._dispatch()

    # The base model saves each register in Python, which takes most of the time here.
    def _enter(self, number):
        u = self.uc
        sp = u.reg_read(UC_ARM_REG_SP)
        frame = sp - 32 & ~7
        saved = u.context_save()
        if 0x20000000 <= frame < 0x20024000:
            values = [u.reg_read(r) for r in (*board_model.REGS, UC_ARM_REG_XPSR)]
            u.mem_write(frame, struct.pack("<8I", *[v & 0xFFFFFFFF for v in values]))
        self.stack.append((number, saved))
        u.reg_write(UC_ARM_REG_SP, frame)
        u.reg_write(UC_ARM_REG_LR, board_model.RETURN | 1)
        u.reg_write(UC_ARM_REG_IPSR, number)
        u.reg_write(UC_ARM_REG_PC, self.r32(self.r32(0xE000ED08) + 4 * number))

    def _leave(self):
        self.uc.context_restore(self.stack.pop()[1])

    # Flash rules of this design
    def _may_change(self, address, pc):
        if STATE <= address < STATE + PAGE:
            return True     # only the loader and the last resort; checked by the tests
        if JOURNAL <= address < SLOTS[0]:
            return True
        if any(base + 128 <= address < base + 140 for base in SLOTS):
            return True     # marks after the header, also of the running slot
        if SETTINGS <= address < SETTINGS + 2 * PAGE:
            return not STAGE_END > pc       # the application's own, never the first stage's
        return any(base <= address < end and not base <= pc < end for base, end in zip(SLOTS, SLOT_END))

    def _flash_write(self, u, access, a, size, value, _):
        value &= (1 << 8 * size) - 1
        pc = u.reg_read(UC_ARM_REG_PC)
        old = self.r32(a & ~3)
        if size != 4 or a & 3 or not self.r32(0x40022010) & 1 or self.unlocked < 2:
            self.violations.append(("bad flash store", hex(a), hex(pc)))
        if not self._may_change(a, pc):
            self.violations.append(("store outside the update area", hex(a), hex(pc)))
        if old != 0xFFFFFFFF and value != 0:
            self.violations.append(("programmed twice", hex(a), hex(old), hex(value)))
        if SETTINGS <= a < SETTINGS + 2 * PAGE and self.motors() == "driven":
            self.violations.append(("settings written while the motors are driven", hex(a)))
        mode = self._operation("program")
        new = old & value
        self.log.append(("write", a, value))
        if mode == "before" or self.flash_refuses or self.refuse("write", a):
            new = old
        elif mode == "torn":
            new |= old & self.random.getrandbits(32)
        self.store = (a, new)
        if mode:
            u.emu_stop()

    def _erase(self):
        page = self.r32(0x40022014) & ~(PAGE - 1)
        pc = self.uc.reg_read(UC_ARM_REG_PC)
        if self.unlocked < 2 or not self._may_change(page, pc):
            self.violations.append(("erase outside the update area", hex(page), hex(pc)))
            return
        if self.motors() == "driven":
            self.violations.append(("erased while the motors are driven", hex(page)))
        if SETTINGS <= page < SETTINGS + 2 * PAGE and self.next_tick is not None:
            self.violations.append(("settings erased after the start", hex(page)))
        self.time += 20000
        mode = self._operation("erase")
        self.log.append(("erase", page))
        if mode != "before" and not self.flash_refuses and not self.refuse("erase", page):
            old = self.uc.mem_read(page, PAGE)
            self.uc.mem_write(page, torn_erase(old, self.random) if mode == "torn" else b"\xff" * PAGE)
        if mode:
            self.uc.emu_stop()

    # Running
    def start(self, power_loss=True):
        self.where = self.boot(loader=True, power_loss=power_loss)
        if self.where == "application":
            self.where = "stage"
        else:
            # The loader keeps a set ready word when a transfer starts, so a transfer cut off
            # after this point would leave code that only SWD can replace.
            assert self.r32(STATE) != READY, "in the factory loader with the ready word set"
        return self

    def advance(self, seconds, until=None):
        """Run through any number of resets. Stops in the loader."""
        end = self.time + seconds * 1e6
        while self.time < end and self.where != "loader":
            cause = self.run((end - self.time) / 1e6, until)
            if cause is None:
                break
            self.causes.append(cause)
            self.start(power_loss=False)
        return self.where

    def decide(self):
        """Loader and stage only. Returns (slot, on trial) or "loader"."""
        self.stop_at_launch = True
        count = len(self.launches)
        self.advance(60, lambda m: len(m.launches) > count)
        self.stop_at_launch = False
        return self.launches[-1] if len(self.launches) > count else self.where

    def image(self):
        return bytes(self.uc.mem_read(FLASH, 0x80000))

    def journal(self):
        return journal_records(self.image())[-1]

    def sanity(self):
        """The rules that hold in every scenario."""
        assert not self.violations, self.violations[:5]
        assert page_hash(self.image()) == page_hash(self.start_flash), "protected flash changed"


def torn_erase(old, random):
    return bytes(b | random.getrandbits(8) for b in old)


def replay(flash, log, index, mode, random):
    """Flash content after a power cut in operation `index` of the log."""
    image = bytearray(flash)
    for number, entry in enumerate(log[:index + 1]):
        last = number == index
        if last and mode == "before":
            break
        offset = entry[1] - FLASH
        if entry[0] == "erase":
            old = image[offset:offset + PAGE]
            image[offset:offset + PAGE] = torn_erase(old, random) if last and mode == "torn" else b"\xff" * PAGE
        else:
            old = struct.unpack_from("<I", image, offset)[0]
            new = old & entry[2]
            if last and mode == "torn":
                new |= old & random.getrandbits(32)
            struct.pack_into("<I", image, offset, new)
    return image


# UART5 requests, built independently of the C++ code
QUERY, BEGIN, DATA, FINISH, ACTIVATE, ABORT = 1, 2, 3, 4, 5, 6
CODES = ("OK BUSY NOT_READY MOTORS_ACTIVE BAD_REQUEST BAD_HEADER ALREADY_RUNNING REJECTED_BEFORE NO_SESSION "
         "WRONG_OFFSET INCOMPLETE CHECK_FAILED FLASH_FAILED LOW_SUPPLY").split()


def frame(kind, payload=b"", sequence=0):
    body = struct.pack("<BBH", kind, sequence, len(payload)) + payload
    return b"\xe7\x5c" + body + struct.pack("<I", zlib.crc32(body))


def replies(data):
    found, at = [], 0
    while (at := data.find(b"\xe7\x5c", at)) >= 0 and len(data) >= at + 66:
        body = data[at + 2:at + 62]
        if struct.unpack_from("<I", data, at + 62)[0] == zlib.crc32(body):
            f = struct.unpack("<BBHBBBBII8s8sBB2x20sI", body)
            found.append(dict(type=f[0] & 0x7F, sequence=f[1], code=CODES[f[3]], slot=f[4], trial=f[5],
                              healthy=f[6], session=f[7], next=f[8], build=f[9], rejected=f[10],
                              result=f[11], version=f[13].rstrip(b"\0").decode(), unit=f[14]))
            at += 66
        else:
            at += 1
    return found


class Camera:
    """Sends raw requests to the running application."""

    def __init__(self, rig):
        self.rig, self.sequence = rig, 0

    def raw(self, data, timeout=0.3, want=1):
        rig = self.rig
        if rig.where not in ("A", "B"):
            rig.advance(timeout)
            return b""
        rig.transmitted[5] = b""
        rig.advance(len(data) / 23040)      # time on the wire
        if rig.r32(0x40020094) & 1:         # the receive DMA runs
            rig.receive(5, data)
        rig.advance(timeout, lambda m: len(m.transmitted[5]) >= 66 * want and len(replies(m.transmitted[5])) >= want)
        return rig.transmitted[5]

    def ask(self, kind, payload=b"", timeout=0.3):
        self.sequence = self.sequence + 1 & 0xFF
        answer = [r for r in replies(self.raw(frame(kind, payload, self.sequence), timeout))
                  if r["sequence"] == self.sequence and r["type"] == kind]
        return answer[0] if answer else None

    def until_answer(self, seconds=6):
        """Wait for the first reply after a start."""
        end = self.rig.time + seconds * 1e6
        while self.rig.time < end and self.ask(QUERY, timeout=0.02) is None:
            pass

    def until_healthy(self, seconds=12):
        seen = {}

        def healthy(m):         # reads the journal only after flash has changed
            key = len(m.log)
            if key not in seen:
                seen[key] = m.journal()["unfinished"] == 0
            return seen[key] and m.where in ("A", "B")
        self.rig.advance(seconds, healthy)

    def blocks(self, header, image, start=0):
        session = struct.unpack_from("<I", header, 124)[0]
        return [struct.pack("<II", session, at) + image[at:at + 128] for at in range(start, len(image), 128)]

    def send(self, header, image):
        """Begin, all blocks and finish. Returns the last reply."""
        answer = self.ask(BEGIN, header)
        if answer is None or answer["code"] != "OK":
            return answer
        for block in self.blocks(header, image):
            answer = self.ask(DATA, block)
            if answer is None or answer["code"] != "OK":
                return answer
        return self.finish(header)

    def finish(self, header):
        for _ in range(200):
            answer = self.ask(FINISH, header[124:128])
            if answer is None or answer["code"] != "BUSY":
                return answer
            self.rig.advance(0.005)
        return answer

    def trial(self, queries=200, interval=0.1):
        """Query until the trial is over."""
        self.rig.advance(0.2)
        for _ in range(queries):
            answer = self.ask(QUERY)
            if answer and answer["trial"] and answer["healthy"]:    # as the sender does
                self.ask(BEGIN, pack.slot_header(bytes(0x204), 1 - answer["slot"], answer["build"], ""))
            if answer and not answer["trial"]:
                return answer
            if self.rig.where == "loader":
                return None
            if answer is None and self.rig.launches and self.rig.launches[-1][1] and self.rig.journal()["candidate"] == pack.NO_SLOT:
                return None     # confirmed, yet it does not answer
            self.rig.advance(interval)
        return None


EXCHANGE = ctypes.CFUNCTYPE(ctypes.c_size_t, ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t,
                            ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.c_uint32)
WAIT = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_uint32)
DISARMED = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p)
OUTCOMES = "NOTHING_TO_DO INSTALLED ROLLED_BACK REJECTED INTERRUPTED NO_UPDATER CARD_NOT_WRITABLE".split()


class Sender:
    """The real C++ sender, talking to a Rig. filter(data) may change or drop traffic."""

    def __init__(self, rig, library=None):
        self.camera = Camera(rig)
        self.library = ctypes.CDLL(str(library or BUILD / "sender.so"))
        self.sent = []                  # request types
        self.disarmed = lambda: True
        self.to_gimbal = self.to_camera = lambda data: data

    def run(self, card):
        def exchange(_context, data, length, reply, capacity, timeout_ms):
            request = bytes(data[:length])
            self.sent.append(request[2])
            request = self.to_gimbal(request)
            answer = self.to_camera(self.camera.raw(request, timeout_ms / 1000))[:capacity]
            ctypes.memmove(reply, answer, len(answer))
            return len(answer)

        def wait(_context, ms):
            self.camera.rig.advance(ms / 1000)
        return OUTCOMES[self.library.run_sender(str(card).encode(), None, EXCHANGE(exchange), WAIT(wait),
                                                DISARMED(lambda _context: self.disarmed()))]


def write_card(card, build, **change):
    card = Path(card)
    data = change.get("package", build.package())
    (card / "A8GIMBAL.PKG").write_bytes(data)
    (card / "A8GIMBAL.TXT").write_text(change.get("manifest", pack.manifest(data)))
    return card


def result(card):
    path = Path(card) / "A8GIMBAL_RESULT.TXT"
    return dict(line.split("=", 1) for line in path.read_text().splitlines()) if path.exists() else {}


# The board model needs about six seconds per simulated second of the full application, so
# test builds wait less. The durations are the only difference. The long case in sweep.py
# runs the release build with its real times.
SHORT_TIMES = (
    ("boards/siyi_a8/main.cpp", "HEALTHY_US = 5000000;", "HEALTHY_US = 300000;"),
    ("selfupdate/receiver.cpp", "HEALTHY_EARLIEST_US = 4000000;", "HEALTHY_EARLIEST_US = 200000;"),
    ("selfupdate/receiver.cpp", "STABLE_US = 600000000;", "STABLE_US = 1500000;"),
    ("selfupdate/receiver.cpp", "TRIAL_HEALTHY_US = 10000000;", "TRIAL_HEALTHY_US = 300000;"),
    ("selfupdate/receiver.cpp", "TRIAL_TIMEOUT_US = 120000000;", "TRIAL_TIMEOUT_US = 2500000;"),
    ("selfupdate/receiver.cpp", "SESSION_TIMEOUT_US = 10000000;", "SESSION_TIMEOUT_US = 1000000;"),
)


def build_tree(out, *changes, base=None, source=ROOT / "gimbal_mcu"):
    """Build a copy of the source, or of an earlier build, with (file, old, new) replacements."""
    import shutil
    out = Path(out)
    tree = out / "src"
    shutil.rmtree(out, ignore_errors=True)
    if base:
        shutil.copytree(base, out, ignore=shutil.ignore_patterns("names.json"))
    else:
        shutil.copytree(source, tree, ignore=shutil.ignore_patterns("__pycache__", "tests", "docs", "tools", "sim"))
    for file, old, new in changes:
        text = (tree / file).read_text()
        assert text.count(old) == 1, f"{file}: {old!r} found {text.count(old)} times"
        (tree / file).write_text(text.replace(old, new))
    done = subprocess.run(["make", "-s", "-j2", "-f", str(source / "selfupdate/build.mk"), f"SRC={tree}", f"OUT={out}"],
                          cwd=source.parent, capture_output=True, text=True)
    assert done.returncode == 0, done.stderr[-2000:]
    return Build(out)
