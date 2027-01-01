"""Independent power-loss model for the first stage. It shares no flash model with rig.py.

review_flash.py STAGE_BIN RECORDED_PICKLE OLD_DIR NEW_DIR SHARD SHARDS SEEDS

A cut leaves weak bits. Programming stops in one half-word; erasing stops with any mix of bits.
A weak bit reads differently on each read, or reads as intended for the first few reads and
wrongly after that, or the other way round. Cuts also hit the first stage itself, several times in
a row. Between starts a model of the application marks a start healthy, confirms a trial, or
begins another update, and may be cut as well.
"""
import hashlib
import os
import pickle
import random
import struct
import sys
import zlib
from collections import Counter
from pathlib import Path

from unicorn import (UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc,
                     UcError)
from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_SP

FLASH, PAGE, STAGE, JOURNAL, STATE = 0x08000000, 2048, 0x08003800, 0x08005800, 0x0807F800
SLOTS = (0x08006800, 0x08041800)
MARKS_FAILED = (SLOTS[0] + 136, SLOTS[1] + 136)     # set by the stage after a fallback
READY, NO_SLOT = 0x55AA55AA, 0xFF
F_STS, F_CTRL, F_ADD = 0x4002200C, 0x40022010, 0x40022014


class Cut(Exception):
    pass


# The marks at 128 to 139 in a slot may stay weak. They count only if the whole journal is lost.
class Flash:
    """Words with weak bits. weak[address] = [mask, style, reads left, intended]."""

    def __init__(self, data, rng):
        self.data, self.rng, self.weak = bytearray(data), rng, {}
        self.left = None        # operations until the next cut
        self.log = 0

    def get(self, a):
        return struct.unpack_from("<I", self.data, a - FLASH)[0]

    def put(self, a, value):
        struct.pack_into("<I", self.data, a - FLASH, value)

    def read(self, a):
        cell = self.weak.get(a)
        if cell is None:
            return self.get(a)
        mask, style, count, intended = cell
        value = self.get(a)
        if style == "noise":
            value = value & ~mask | self.rng.getrandbits(32) & mask
        else:
            cell[2] -= 1
            good = count > 0 if style == "fades" else count <= 0
            value = value & ~mask | (intended if good else ~intended) & mask
        self.put(a, value)
        return value

    def _weaken(self, a, mask, intended, style):
        if mask:
            self.weak[a] = [mask, style, self.rng.choice((1, 1, 2, 3, 5, 8)), intended]

    def _cut_now(self):
        self.log += 1
        if self.left is None:
            return False
        self.left -= 1
        return self.left < 0

    def program(self, a, value):
        old = self.read(a)
        cut = self._cut_now()
        if not cut:
            self.put(a, old & value)
            if a in self.weak:          # bits programmed again are solid zeros, the others stay weak
                self.weak[a][0] &= value
                if not self.weak[a][0]:
                    del self.weak[a]
            return
        style = self.rng.choice(("noise", "fades", "recovers", "solid"))
        pending, new, mask = ~value & 0xFFFFFFFF & old, old, 0
        stage = self.rng.randrange(5)   # none, low half partly, low half, high half partly, all but weak
        for half, partly, whole in ((0xFFFF, 1, 2), (0xFFFF0000, 3, 9)):
            bits = pending & half
            if stage >= whole or stage == 4:
                new &= ~bits
                if stage == 4:
                    mask |= bits & self.rng.getrandbits(32) & self.rng.getrandbits(32)
            elif stage == partly:
                new &= ~(bits & self.rng.getrandbits(32))
                mask |= bits & self.rng.getrandbits(32)
        self.put(a, new)
        if style != "solid":
            self._weaken(a, mask, old & value, style)
        raise Cut

    def erase(self, page):
        if not self._cut_now():
            self.data[page - FLASH:page - FLASH + PAGE] = b"\xff" * PAGE
            for a in [a for a in self.weak if page <= a < page + PAGE]:
                del self.weak[a]
            return
        style = self.rng.choice(("noise", "fades", "recovers", "solid"))
        depth = self.rng.choice((0.02, 0.3, 0.9, 0.995))
        for a in range(page, page + PAGE, 4):
            old, done, mask = self.read(a), 0, 0
            zeros = ~old & 0xFFFFFFFF
            for bit in range(32):
                if zeros >> bit & 1:
                    if self.rng.random() < depth:
                        done |= 1 << bit
                    if self.rng.random() < 0.15:
                        mask |= 1 << bit
            self.put(a, old | done)
            self.weak.pop(a, None)
            if style != "solid":
                # "as intended" is the old value here: the page reads as before, then does not
                self._weaken(a, mask, old, style)
        raise Cut


class Stage:
    def __init__(self):
        u = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.mem_map(FLASH, 0x80000)
        u.mem_map(0x20000000, 0x24000)
        u.mem_map(0x40000000, 0x30000)
        u.mem_map(0xE000E000, 0x1000)
        u.hook_add(UC_HOOK_MEM_WRITE, self._store, begin=FLASH, end=FLASH + 0x7FFFF)
        u.hook_add(UC_HOOK_MEM_WRITE, self._control, begin=F_CTRL, end=F_CTRL + 3)
        u.hook_add(UC_HOOK_MEM_WRITE, self._system, begin=0xE000ED0C, end=0xE000ED0F)
        for begin, end in ((JOURNAL, SLOTS[0] + PAGE - 1), (SLOTS[1], SLOTS[1] + PAGE - 1), (STATE, STATE + PAGE - 1)):
            u.hook_add(UC_HOOK_MEM_READ, self._load, begin=begin, end=end)
        self.hooks = []

    def _stop(self, why):
        self.why = self.why or why
        self.u.emu_stop()

    def _load(self, u, _access, a, size, _value, _):
        if self.flash.weak:
            word = a & ~3
            if word in self.flash.weak:
                u.mem_write(word, struct.pack("<I", self.flash.read(word)))

    def _store(self, u, _access, a, size, value, _):
        if self.why:
            return
        value &= 0xFFFFFFFF
        if size != 4 or not struct.unpack("<I", u.mem_read(F_CTRL, 4))[0] & 1:
            return self._stop("bad store")
        if not (JOURNAL <= a < SLOTS[0] or STATE <= a < STATE + PAGE or a in MARKS_FAILED):
            return self._stop("stage wrote a slot")
        try:
            self.flash.program(a, value)
        except Cut:
            self._stop("cut")
        self.fix = a

    def _control(self, u, _access, a, size, value, _):
        self._settle()
        if value & 0x40 and not self.why:
            page = struct.unpack("<I", u.mem_read(F_ADD, 4))[0] & ~(PAGE - 1)
            if not (JOURNAL <= page < SLOTS[0] or page == STATE):
                return self._stop("stage erased a slot")
            try:
                self.flash.erase(page)
            except Cut:
                self._stop("cut")
            u.mem_write(page, bytes(self.flash.data[page - FLASH:page - FLASH + PAGE]))

    def _settle(self):
        if self.fix is not None:
            self.u.mem_write(self.fix, struct.pack("<I", self.flash.get(self.fix)))
            self.fix = None

    def _system(self, u, *_):
        self._stop("reset")

    def start(self, flash):
        """One power-up. Returns "A", "B", "At", "Bt", "loader", "cut" or a fault."""
        if flash.read(STATE) != READY:
            return "loader"
        u, self.flash, self.why, self.fix = self.u, flash, None, None
        u.mem_write(FLASH, bytes(flash.data))
        u.mem_write(0x20000000, flash.rng.randbytes(0x12000))
        u.mem_write(0x40021024, struct.pack("<I", 0x0C000000))
        u.mem_write(F_STS, bytes(12))
        for hook in self.hooks:
            u.hook_del(hook)
        entries = {struct.unpack_from("<I", flash.data, b + PAGE + 4 - FLASH)[0] & ~1: i for i, b in enumerate(SLOTS)}
        found = []

        def enter(u, pc, _size, _):
            found.append(entries[pc])
            u.emu_stop()
        self.hooks = [u.hook_add(UC_HOOK_CODE, enter, begin=e, end=e) for e in entries]
        u.reg_write(UC_ARM_REG_SP, 0x20002010)
        try:
            u.emu_start(struct.unpack_from("<I", flash.data, STAGE + 4 - FLASH)[0] | 1, 0, count=60_000_000)
        except UcError as error:
            return self.why or f"fault {error} at {u.reg_read(UC_ARM_REG_PC):#x}"
        self._settle()
        if self.why:
            return "loader" if self.why == "reset" and flash.read(STATE) != READY else self.why
        if not found:
            return f"hang at {u.reg_read(UC_ARM_REG_PC):#x}"
        handoff = struct.unpack("<5I", u.mem_read(0x200104C0, 20))
        assert handoff[1] == found[0]
        return "AB"[found[0]] + ("t" if handoff[2] else "")


# --- the application's journal use, written from docs/self-update.md and store.cpp ---

def record(sequence, state):
    body = struct.pack("<II8B8sI", 0x314E524A, sequence, *state[:8], state[8], ~sequence & 0xFFFFFFFF)
    return body + struct.pack("<I", zlib.crc32(body))


def newest(flash):
    best = None
    for i in range(128):
        raw = struct.pack("<8I", *(flash.read(JOURNAL + 32 * i + 4 * w) for w in range(8)))
        f = struct.unpack("<II8B8sII", raw)
        if f[0] == 0x314E524A and f[11] == ~f[1] & 0xFFFFFFFF and f[12] == zlib.crc32(raw[:28]) and f[2] < 2 and \
                f[3] in (NO_SLOT, 1 - f[2]) and (best is None or f[1] > best[1]):
            best = (i, f[1], list(f[2:11]))
    return best


def write_words(flash, at, data):
    for i in range(0, len(data), 4):
        word = struct.unpack_from("<I", data, i)[0]
        if flash.read(at + i) != 0xFFFFFFFF:
            return False
        if word != 0xFFFFFFFF:
            flash.program(at + i, word)
            if flash.read(at + i) != word:
                return False
    return True


def journal_write(flash, state):
    last = newest(flash)
    index, sequence = (last[0], last[1] + 1) if last else (63, 1)
    home = last[0] // 64 if last else 1
    index = last[0] + 1 if last else 64
    data = record(sequence, state)
    while index < 64 * (home + 1):
        at = JOURNAL + 32 * index
        if all(flash.read(at + 4 * w) == 0xFFFFFFFF for w in range(8)) and write_words(flash, at, data):
            return True
        index += 1
    page = JOURNAL + (1 - home) * PAGE
    flash.erase(page)
    return any(write_words(flash, page + 32 * n, data) for n in range(4))


def application(flash, slot, trial, action):
    """What the running image does to flash. Slot and trial are what the stage told it."""
    found = newest(flash)
    if not found:
        return
    s = found[2]            # active candidate previous_ok result starts crashes unfinished reserved rejected
    if trial:
        if action != "idle" and s[1] == slot:
            s[:7] = [slot, NO_SLOT, 1, 1, 0, 0, 0]
            journal_write(flash, s)
        return
    if action != "idle" and s[0] == slot and s[6]:
        s[5] = s[6] = 0
        journal_write(flash, s)
    if action == "begin" and (found := newest(flash)):
        s = found[2]
        s[1:5] = [NO_SLOT, 0, 0, 0]
        if journal_write(flash, s):
            flash.erase(SLOTS[1 - slot])
            for n in range(2):
                flash.erase(SLOTS[1 - slot] + PAGE * (n + 1))


def apply(flash, entry):
    if entry[0] == "erase":
        flash.erase(entry[1])
    else:
        flash.program(entry[1], entry[2])


def chain(stage, prefix, entry, rng, images, tally):
    flash = Flash(prefix, rng)
    if entry:
        flash.left = 0
        try:
            apply(flash, entry)
        except Cut:
            pass
    history, trials, confirmed = [], 0, None
    for _ in range(14):
        flash.left = rng.randrange(0, 12) if rng.random() < (0.3 if entry else 0.5) else None
        choice = stage.start(flash)
        history.append(choice)
        if choice == "cut":
            continue
        if choice[0] not in "AB" or choice == "loader":
            return history, choice
        slot = "AB".index(choice[0])
        base = SLOTS[slot]
        size = struct.unpack_from("<I", flash.data, base + 12 - FLASH)[0]
        body = bytes(flash.data[base + PAGE - FLASH:base + PAGE - FLASH + size])
        if hashlib.sha256(body).digest() not in images or any(
                base <= a < base + PAGE * 118 and not base + 128 <= a < base + 140 for a in flash.weak):
            return history, "started a slot with damaged or weak flash"
        if confirmed is not None and choice != confirmed:
            return history, f"left the confirmed image {confirmed} without a failure"
        trials += choice.endswith("t")
        action = rng.choice(("idle", "healthy", "healthy", "begin"))
        flash.left = rng.randrange(0, 20) if rng.random() < 0.3 else None
        whole = flash.left is None
        try:
            application(flash, slot, choice.endswith("t"), action)
        except Cut:
            whole = False
            history.append("app cut")
        if whole and action != "idle":
            confirmed = choice[0]
    tally["most trial starts"] = max(tally["most trial starts"], trials)
    return history, None


def main(stage_path, recorded, old, new, shard, shards, seeds):
    shard, shards, seeds = int(shard), int(shards), int(seeds)
    stage = Stage()
    image, log = pickle.loads(Path(recorded).read_bytes())
    image = bytearray(image)
    code = Path(stage_path).read_bytes()
    image[STAGE - FLASH:STAGE - FLASH + len(code)] = code
    images = {hashlib.sha256((lambda b: b + b"\xff" * (-len(b) % 4))(Path(d, s, "app.bin").read_bytes())).digest()
              for d in (old, new) for s in ("slot_a", "slot_b")}
    tally, problems, number = Counter(), Counter(), 0
    for index, entry in enumerate(log):
        control = entry[0] == "erase" or entry[1] < SLOTS[0] or entry[1] < SLOTS[1] + PAGE
        if "REVIEW_PAGES_ONLY" not in os.environ and (control or index % 97 == 0):
            for seed in range(seeds if control else max(1, seeds // 20)):
                number += 1
                if number % shards != shard:
                    continue
                rng = random.Random(f"{index}/{seed}")
                history, problem = chain(stage, image, entry, rng, images, tally)
                tally["chains"] += 1
                tally["starts"] += len(history)
                if problem:
                    problems[problem] += 1
                    if problems[problem] <= 3:
                        print(f"op {index}/{len(log)} {entry[0]} {entry[1]:#x} seed {seed}: {problem}: {history}")
        offset = entry[1] - FLASH
        if entry[0] == "erase":
            image[offset:offset + PAGE] = b"\xff" * PAGE
        else:
            struct.pack_into("<I", image, offset, struct.unpack_from("<I", image, offset)[0] & entry[2])
    # Nearly full journal pages, so that the page change is cut as well. The log ends with both images good.
    for number in range(shard, seeds * 12, shards):
        rng = random.Random(f"page/{number}")
        flash = bytearray(image)
        used = 64 * rng.choice((1, 2, 3, 4)) - rng.randrange(0, 4)
        state = rng.choice(([0, NO_SLOT, 1, 0], [1, NO_SLOT, 1, 1], [0, 1, 0, 0], [1, 0, 0, 0]))
        flash[JOURNAL - FLASH:JOURNAL - FLASH + 2 * PAGE] = b"\xff" * 2 * PAGE
        for n in range(max(0, (used - 1) // 64 * 64 - 64), used):     # older records name the other slot
            fields = [*state, 0, 0, 0, 0, bytes(8)] if n == used - 1 else [1 - state[0], NO_SLOT, 0, 0, 0, 0, 0, 0, bytes(8)]
            at = JOURNAL - FLASH + 32 * (n % 128)
            flash[at:at + 32] = record(n + 1, fields)
        expected = {"AB"[state[0]]} | ({"AB"[state[1]], "AB"[state[1]] + "t"} if state[1] != NO_SLOT else set())
        history, problem = chain(stage, flash, None, rng, images, tally)
        strange = [h for h in history if h not in expected | {"cut", "app cut"}]
        problem = problem or (f"ran {strange[0]}, which no newest record named" if strange else None)
        tally["page chains"] += 1
        tally["starts"] += len(history)
        if problem:
            problems[problem] += 1
            if problems[problem] <= 3:
                print(f"page chain {number} used {used} state {state}: {problem}: {history}")
    print(dict(tally), "problems:", dict(problems))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
