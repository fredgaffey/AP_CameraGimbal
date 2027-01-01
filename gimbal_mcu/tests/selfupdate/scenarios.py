"""What must hold for updates from the microSD card. Each scenario raises on failure."""
import ctypes
import hashlib
import random
import struct
import tempfile
from pathlib import Path

from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_FAULTMASK, UC_ARM_REG_PC

import rig
from rig import (ABORT, ACTIVATE, BEGIN, DATA, FINISH, FLASH, JOURNAL, PAGE, QUERY, READY, SLOTS, STATE, Camera, Rig,
                 Sender, installed, pack, put, replay, result, write_card)

OLD, NEW = (0, False), (1, True)        # confirmed slot A, and slot B on trial


def need(condition, *message):
    if not condition:
        raise AssertionError(" ".join(str(m) for m in message) or "failed")


def boot(flash, seed=1):
    return Rig(flash, seed).start()


def decide(flash, seed=1):
    """One power-up. Returns the decision and the flash afterwards."""
    m = boot(flash, seed)
    choice = m.decide()
    m.sanity()
    return choice, m.image(), m


def ready(build):
    m = boot(installed(build))
    camera = Camera(m)
    camera.until_healthy()
    need(m.where == "A" and m.journal()["unfinished"] == 0, "first install is not healthy")
    return m, camera


def staged(ctx, build=None, confirmed=0):
    """Flash with a checked image waiting for its first trial start."""
    flash = installed(ctx.old)
    put(flash, SLOTS[1], (build or ctx.new).slot_bytes(1, confirmed))
    put(flash, JOURNAL, pack.record(1) + pack.record(2, candidate=1))
    return flash


def both(ctx, **journal):
    """Old image active, new image as the confirmed previous one."""
    flash = staged(ctx, confirmed=2)
    put(flash, JOURNAL, pack.record(1) + pack.record(2, previous_ok=1, **journal))
    return flash


def intact(ctx, flash, slot):
    """The launched slot holds exactly one of the two good images."""
    base = SLOTS[slot] + PAGE - FLASH
    return any(flash[base:base + len(b.images[slot])] == b.images[slot] for b in (ctx.old, ctx.new))


def sha256_of_every_length(ctx):
    """Images end anywhere in a 64-byte block, so the padding must be right for each length."""
    library = ctypes.CDLL(str(ctx.library))
    data, digest = random.Random(1).randbytes(260), ctypes.create_string_buffer(32)
    for length in range(len(data)):
        library.sha256(data, ctypes.c_size_t(length), digest)
        need(digest.raw == hashlib.sha256(data[:length]).digest(), "wrong digest for length", length)


# --- Update ---------------------------------------------------------------------

def updates_from_card(ctx):
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        sender = Sender(m, ctx.library)
        need(sender.run(card) == "NOTHING_TO_DO" and set(sender.sent) == {QUERY}, "acted without a manifest")
        write_card(card, ctx.new)
        need(sender.run(card) == "INSTALLED", result(card))
        need(m.where == "B" and m.journal()["active"] == 1 and m.journal()["previous_ok"] == 1, m.journal())
        need(result(card)["state"] == "installed" and len(result(card)) == 5, result(card))
        for _ in range(2):
            sender.sent.clear()
            need(sender.run(card) == "NOTHING_TO_DO" and set(sender.sent) == {QUERY}, "installed again", sender.sent)
        # The next update goes the other way, into slot A.
        Camera(m).until_healthy()
        write_card(card, ctx.newer)
        need(sender.run(card) == "INSTALLED", result(card))
        need(m.where == "A" and m.journal()["active"] == 0, m.journal())
    need(m.causes == ["software"] * 2, m.causes)
    need(not any(STATE <= entry[1] < STATE + PAGE for entry in m.log), "ready page touched")
    m.sanity()


def updates_over_a_bad_link(ctx):
    m, _ = ready(ctx.old)
    noise = random.Random(5)

    def damage(data):
        chance = noise.random()
        if chance < 0.04:
            return b""
        if chance < 0.08 and data:
            at = noise.randrange(len(data))
            return data[:at] + bytes([data[at] ^ 1 << noise.randrange(8)]) + data[at + 1:]
        if chance < 0.10:
            return data[:len(data) // 2]
        return noise.randbytes(noise.randrange(4)) + data + (data if chance > 0.95 else b"")
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        sender.to_gimbal = sender.to_camera = damage
        need(sender.run(card) == "INSTALLED", result(card))
    need(m.journal()["active"] == 1, m.journal())
    m.sanity()


def block_rules(ctx):
    m, camera = ready(ctx.old)
    header, image = ctx.new.headers[1], ctx.new.images[1]
    blocks = camera.blocks(header, image)
    need(camera.ask(DATA, blocks[0])["code"] == "NO_SESSION")
    need(camera.ask(BEGIN, header)["code"] == "OK")
    need(camera.ask(DATA, blocks[0])["next"] == 128)
    writes = len(m.log)
    for wrong in (blocks[0], blocks[2], blocks[16], blocks[-1]):        # repeated, early, last
        answer = camera.ask(DATA, wrong)
        need((answer["code"], answer["next"]) == ("WRONG_OFFSET", 128), answer)
    damaged = bytearray(rig.frame(DATA, blocks[1], 7))
    for at in (3, 20, 100, len(damaged) - 1):
        damaged[at] ^= 4
        need(not rig.replies(camera.raw(bytes(damaged), 0.05)), "answered a damaged block")
        damaged[at] ^= 4
    need(camera.ask(DATA, blocks[1][:60])["code"] == "BAD_REQUEST", "short block")
    need(camera.ask(DATA, b"\1" * 4 + blocks[1][4:])["code"] == "NO_SESSION")
    need(camera.ask(FINISH, header[124:128])["code"] == "INCOMPLETE", "truncated image accepted")
    need(len(m.log) == writes, "a refused block reached flash")
    need(camera.ask(BEGIN, header)["next"] == 128, "a repeated begin must carry on")
    for block in blocks[1:]:
        need(camera.ask(DATA, block)["code"] == "OK")
    need(camera.ask(DATA, struct.pack("<I", struct.unpack_from("<I", header, 124)[0]) +
                    struct.pack("<I", len(image)) + bytes(128))["code"] == "BAD_REQUEST", "block past the end")
    need(camera.finish(header)["code"] == "OK")
    m.sanity()


def wrong_image_is_refused(ctx):
    """Blocks with good CRCs that do not add up to the announced image."""
    m, camera = ready(ctx.old)
    image = bytearray(ctx.new.images[1])
    image[5000] ^= 1
    answer = camera.send(ctx.new.headers[1], bytes(image))
    need(answer["code"] == "CHECK_FAILED", answer)
    need(camera.ask(ACTIVATE)["code"] == "NO_SESSION")
    need(m.journal()["candidate"] == pack.NO_SLOT, m.journal())
    # SHA-256 is right, but the image cannot run there.
    good = ctx.new.images[1]
    for change in ((0, 0x20010800), (0, 0x20000004), (4, SLOTS[0] + PAGE + 0x301), (60, 0), (0x200, 0x732E),
                   (0, 0x20010004), (60, SLOTS[1] + PAGE + 0x400), (60, SLOTS[1] + PAGE + len(good) | 1)):
        bad = bytearray(good)
        struct.pack_into("<I", bad, *change)
        header = pack.slot_header(bytes(bad), 1, random.Random(change[1]).randbytes(8), "bad")
        need(camera.send(header, bytes(bad))["code"] == "CHECK_FAILED", "accepted", change)
    m.sanity()
    choice, _, _ = decide(m.image())
    need(choice == OLD, choice)


def refusals(ctx):
    m = boot(installed(ctx.old))
    camera = Camera(m)
    image, build = ctx.new.images[1], ctx.new.id
    header = ctx.new.headers[1]
    camera.until_answer()
    answer = camera.ask(BEGIN, header)
    need(answer["healthy"] == 0 and answer["code"] == "NOT_READY", answer)
    camera.until_healthy()
    for change in (dict(magic=1), dict(board=1), dict(link=SLOTS[0] + PAGE), dict(link=rig.APP), dict(size=0x1F0),
                   dict(size=pack.IMAGE_MAX + 4), dict(size=len(image) + 1), dict(interface=2)):
        need(camera.ask(BEGIN, pack.slot_header(image, 1, build, "x", **change))["code"] == "BAD_HEADER", change)
    need(camera.ask(BEGIN, header[:-1] + bytes([header[-1] ^ 1]))["code"] == "BAD_HEADER")
    need(camera.ask(BEGIN, header[:-1])["code"] == "BAD_REQUEST")
    need(camera.ask(BEGIN, ctx.old.headers[1])["code"] == "ALREADY_RUNNING")
    need(camera.ask(99)["code"] == "BAD_REQUEST")
    m.adc[2, 13] = 700
    m.advance(1)
    answer = camera.ask(BEGIN, header)
    need(answer["code"] == "LOW_SUPPLY", "low supply", answer)
    need(not any(SLOTS[0] <= entry[1] < STATE for entry in m.log), "a refused request changed a slot")
    # On trial, nothing is accepted.
    m = boot(staged(ctx))
    camera = Camera(m)
    camera.until_answer()
    answer = camera.ask(BEGIN, ctx.old.headers[0])
    need(answer["trial"] and answer["code"] == "NOT_READY", answer)
    m.sanity()


def motors_block_updates(ctx):
    """An image whose motors report active, from health to the last request."""
    m, camera = ready(ctx.variant("motors"))
    answer = camera.ask(BEGIN, ctx.new.headers[1])
    need(answer["code"] == "MOTORS_ACTIVE", answer)
    need(not any(SLOTS[0] <= entry[1] < STATE for entry in m.log), "flash changed with active motors")


def regions_do_not_overlap(ctx):
    """Every byte of flash has one owner, and the code agrees with this table."""
    import re
    registers = (rig.ROOT / "gimbal_mcu/boards/siyi_a8/registers.h").read_text() if (
        rig.ROOT / "gimbal_mcu/boards/siyi_a8/registers.h").exists() else ""
    guard, settings = 0x0807D000, 0x0807C000
    need(pack.IMAGE_END == settings == rig.SETTINGS and "SETTINGS_PAGE = SIYI_A8_IMAGE_END;" in registers, "settings moved")
    need(f"MARK_PAGE = 0x{guard:08X}" in registers and f"STATE_PAGE = 0x{STATE:08X}" in registers, "pages moved")
    regions = [("loader", FLASH, 0x3800), ("stage", pack.STAGE, pack.STAGE_SIZE), ("journal", JOURNAL, 2 * PAGE),
               ("slot A", SLOTS[0], pack.SLOT_SIZE), ("slot B", SLOTS[1], pack.SLOT_SIZE),
               ("spare", 0x0807B800, PAGE), ("settings", settings, 2 * PAGE), ("guard", guard, PAGE), ("calibration", 0x0807D800, 4 * PAGE),
               ("loader state", STATE, PAGE)]
    for (name, base, size), following in zip(regions, [r[1] for r in regions[1:]] + [0x08080000]):
        need(base % PAGE == 0 and base + size == following, name, "overlaps or leaves a gap")
    header = (rig.ROOT / "gimbal_mcu/selfupdate/format.h").read_text()
    need(f"WINDOW_END = 0x{settings:08X}" in header, "format.h differs")
    need(SLOTS == (0x08006800, 0x08041000) and pack.IMAGE_MAX == 232 * 1024, "slots moved")
    need(SLOTS[0] + PAGE + pack.IMAGE_MAX == SLOTS[1] and SLOTS[1] + PAGE + pack.IMAGE_MAX == settings - PAGE)


def padded(image, size):
    return image + bytes(size - len(image))


def image_size_limit(ctx):
    """The largest image fits everywhere. One page more is refused by tool, sender and receiver."""
    good, limit = ctx.new.images, pack.IMAGE_MAX
    largest = pack.package([padded(i, limit) for i in good], "0.2")
    try:
        pack.package([padded(i, limit + PAGE) for i in good], "0.2")
    except ValueError as error:
        need("bad image size" in str(error), error)
    else:
        need(False, "the package tool made an image that is too large")
    check, pack.check_image = pack.check_image, lambda *_: None
    try:
        larger = pack.package([padded(i, limit + PAGE) for i in good], "0.2")
        one = pack.package([good[0], padded(good[1], limit + PAGE)], "0.2")     # the file itself would fit
    finally:
        pack.check_image = check
    m, camera = ready(ctx.old)
    writes = len(m.log)
    image = padded(good[1], limit + PAGE)
    need(camera.ask(BEGIN, pack.slot_header(image, 1, ctx.new.id, "0.2"))["code"] == "BAD_HEADER", "receiver")
    for data, sends in ((larger, False), (one, False), (largest, True)):
        with tempfile.TemporaryDirectory() as card:
            write_card(card, ctx.new, package=data)
            sender = Sender(m, ctx.library)
            sender.disarmed = lambda: sender.sent.count(DATA) < 2
            outcome = sender.run(card)
            need((BEGIN in sender.sent) == sends and outcome == ("INTERRUPTED" if sends else "REJECTED"),
                 "sender", len(data), outcome, result(card))
            if not sends:
                need(len(m.log) == writes, "a refused image changed flash")
    # The stage checks and starts a full slot, and nothing of it reaches the settings.
    flash = installed(ctx.old)
    full = padded(good[1], limit)
    put(flash, SLOTS[1], pack.header_page(pack.slot_header(full, 1, ctx.new.id, "0.2"), 2) + full)
    put(flash, JOURNAL, pack.record(1, active=1))
    need(decide(flash)[0] == (1, False), "a full slot does not start")
    m.sanity()


def updates_leave_saved_pages_alone(ctx):
    """From 0x0807C000 on, an update changes nothing. Settings saved during one are kept."""
    import zlib
    words = [1, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]
    saved = struct.pack("<8I", *words)
    saved += struct.pack("<I", zlib.crc32(saved))
    flash = installed(ctx.old)
    put(flash, rig.SETTINGS, b"\xff" * 2 * PAGE)
    put(flash, rig.SETTINGS, saved)
    m = boot(flash)
    camera = Camera(m)
    camera.until_healthy()
    tail = bytes(m.image()[rig.SETTINGS - FLASH:])
    need(tail[:36] == saved, "the application replaced the settings")
    m.log.clear()
    header, image = ctx.new.headers[1], ctx.new.images[1]
    blocks = camera.blocks(header, image)
    need(camera.ask(BEGIN, header)["code"] == "OK")
    for block in blocks[:20]:
        need(camera.ask(DATA, block)["code"] == "OK")
    need(not any(e[1] >= rig.SETTINGS for e in m.log), "the transfer reached the saved pages")
    # A settings write in the middle of the transfer, between two passes of the main loop.
    context = m.uc.context_save()
    m.uc.mem_write(0x20023E00, struct.pack("<7I", *range(0x80, 0x87)))
    need(m.call(m.symbol("settings_flash_save"), 0x20023E00) & 0xFF == 1, "settings were not saved")
    m.uc.context_restore(context)
    tail = bytes(m.image()[rig.SETTINGS - FLASH:])
    writes = len(m.log)
    for block in blocks[20:]:
        need(camera.ask(DATA, block)["code"] == "OK")
    need(camera.finish(header)["code"] == "OK" and camera.ask(ACTIVATE)["code"] == "OK")
    need(camera.trial()["slot"] == 1, "not installed")
    need(bytes(m.image()[rig.SETTINGS - FLASH:]) == tail, "saved pages changed")
    need(not any(e[1] >= rig.SETTINGS for e in m.log[writes:]), "wrote to the saved pages")
    m.sanity()


# --- Trial and rollback ---------------------------------------------------------

def failing_image(ctx, name, seconds, settle=12):
    bad = ctx.variant(name)
    m = boot(staged(ctx, bad))
    camera = Camera(m)
    answer = camera.trial(round(seconds / 0.1))
    need(answer is not None and answer["slot"] == 0, name, "was not rolled back", answer, m.launches)
    need(m.launches == [(1, True)] * 3 + [OLD], m.launches)
    need(answer["rejected"] == bad.id and answer["result"] == 2, answer)
    camera.until_healthy(settle)
    need(camera.ask(BEGIN, bad.headers[1])["code"] == "REJECTED_BEFORE", "a failed image was accepted again")
    with tempfile.TemporaryDirectory() as card:
        write_card(card, bad)
        sender = Sender(m, ctx.library)
        need(sender.run(card) == "ROLLED_BACK" and result(card)["state"] == "rolled_back", result(card))
        sender.sent.clear()
        need(sender.run(card) == "NOTHING_TO_DO" and set(sender.sent) == {QUERY}, sender.sent)
    need(camera.ask(BEGIN, ctx.new.headers[1])["code"] == "OK", "a different image must still be accepted")
    m.sanity()


def crash_rolls_back(ctx):
    failing_image(ctx, "crash", 20)


def hang_rolls_back(ctx):
    failing_image(ctx, "hang", 30)


def sick_image_rolls_back(ctx):
    failing_image(ctx, "sick", 30)


def deaf_image_rolls_back(ctx):
    failing_image(ctx, "deaf", 30)


def release_deaf_rolls_back(ctx):
    """Real times: three trial starts of 120 seconds."""
    failing_image(ctx, "deaf", 420)


def hang_with_watchdog_fed(ctx):
    """Nothing resets this image, so power cycles use up its starts."""
    flash = staged(ctx, ctx.variant("fed"))
    for _ in range(3):
        m = boot(flash)
        m.advance(8, lambda m: m.where in ("A", "B", "loader"))     # the first stage takes a second
        m.advance(1.5)
        need(m.launches == [(1, True)], m.launches)
        flash = m.image()
    need(decide(flash)[0] == OLD, "not rolled back after three power cycles")


def crash_after_confirmation(ctx):
    bad = ctx.variant("crash")
    flash = installed(ctx.old)
    put(flash, SLOTS[1], bad.slot_bytes(1))
    put(flash, JOURNAL, pack.record(1, active=1, previous_ok=1, result=1))
    m = boot(flash)
    Camera(m).until_healthy(20)
    need(m.launches[-1] == OLD and m.launches[:-1] == [(1, False)] * 3, m.launches)
    need(m.journal()["rejected"] == bad.id and m.journal()["result"] == 4, m.journal())
    need(not any(m.journal()[k] for k in ("previous_ok", "crashes", "failures")), m.journal())
    # Without a previous image the factory loader is the last resort.
    m = boot(installed(bad))
    need(m.advance(60) == "loader" and len(m.launches) == 8, m.where, len(m.launches))
    need(m.r32(STATE) != READY)
    m.sanity()


def power_dips_are_not_crashes(ctx):
    """Resets that keep RAM but leave no fault or watchdog evidence."""
    m = Rig(both(ctx))
    m.start()
    for dip in range(5):
        need(m.decide() == OLD, "fell back after power dips", dip)
        m.start(power_loss=False)
    need(m.journal()["crashes"] == 0, m.journal())


def short_power_cycles_reach_the_loader(ctx):
    for flash, count in ((installed(ctx.old), 16), (both(ctx), 16)):
        for cycle in range(count):
            choice, flash, _ = decide(flash)
            need(choice != "loader", "gave up after", cycle)
        need(decide(flash)[0] == "loader", "still not in the loader")


# --- Power loss -----------------------------------------------------------------

def record_update(ctx):
    """Every flash operation from a healthy old image to a confirmed new one."""
    m, camera = ready(ctx.old)
    m.start_flash, m.log = m.image(), []
    need(camera.send(ctx.new.headers[1], ctx.new.images[1])["code"] == "OK")
    need(camera.ask(ACTIVATE)["code"] == "OK")
    answer = camera.trial()
    need(answer and answer["slot"] == 1, "update failed", answer)
    m.sanity()
    return m.start_flash, m.log


def marks(log):
    """Indexes of the trial record and the confirmation record in the log."""
    ends = [i for i, e in enumerate(log) if e[0] == "write" and e[1] < SLOTS[0] and e[1] % 32 == 28]
    need(len(ends) == 4, "unexpected journal traffic", len(ends))   # begin, trial, start, confirm
    return ends[1], ends[3]


def after_cut(ctx, flash, index, mode, trial_at, confirmed_at, deep):
    """Start again after a cut. Later starts must settle on one good image."""
    choices = []
    for start in range(5 if deep else 1):
        choice, flash, _ = decide(flash, index + start)
        need(choice != "loader", "cut", index, mode, "left the unit in the loader")
        need(intact(ctx, flash, choice[0]), "cut", index, mode, "started a damaged image", choice)
        choices.append(choice)
    # A torn or finished last word may or may not count.
    if index < trial_at:
        need(set(choices) == {OLD}, index, mode, choices)
    elif index == trial_at and mode == "after":
        need(choices[0] == NEW, index, mode, choices)
    elif index > confirmed_at or index == confirmed_at and mode == "after":
        need(set(choices) == {(1, False)}, index, mode, choices)
    if deep:
        need(choices[-1] in (OLD, (1, False)), index, mode, "trial never ended", choices)


def cut_cases(log, share, shares, every):
    """All erases, journal words and header words, and a sample of the image words."""
    for index, entry in enumerate(log):
        header = any(base <= entry[1] < base + PAGE for base in SLOTS)
        special = entry[0] == "erase" or entry[1] < SLOTS[0] or header
        near_erase = any(e[0] == "erase" for e in log[max(0, index - 2):index + 2])
        if (special or near_erase or index % every == 0) and index % shares == share:
            yield index, special


def power_cuts(ctx, share=0, shares=1, every=640, seeds=1):
    start, log = ctx.recorded()
    trial_at, confirmed_at = marks(log)
    chooser = random.Random(share)
    for index, deep in cut_cases(log, share, shares, every):
        for mode in ["before", "after"] + ["torn"] * (seeds if deep else 1):
            flash = replay(start, log, index, mode, chooser)
            after_cut(ctx, flash, index, mode, trial_at, confirmed_at, deep)


def cut_then_update(ctx):
    """After a cut in the transfer, sending again completes the update."""
    start, log = ctx.recorded()
    for index in (9, len(log) // 2, marks(log)[0] - 3):
        m = boot(replay(start, log, index, "torn", random.Random(index)))
        camera = Camera(m)
        camera.until_healthy()
        need(camera.send(ctx.new.headers[1], ctx.new.images[1])["code"] == "OK")
        m.sanity()


def cuts_while_deciding(ctx, used=128, trial_starts=(0, 2, 3)):
    """Cuts inside the first stage's own journal writes, also when it changes pages."""
    chooser = random.Random(3)
    for used in (used,):                    # records already in the journal
        # Older records name slot B as confirmed. Falling back to one would be visible.
        records = [pack.record(n + 1, active=1) for n in range(used - 1)] + [pack.record(used, candidate=1)]
        flash = staged(ctx)
        put(flash, JOURNAL, b"".join(records).ljust(2 * PAGE, b"\xff"))
        for starts in range(4):
            m = boot(flash)
            m.decide()
            if starts not in trial_starts:
                flash = m.image()
                continue
            operations = len(m.log)
            need(operations, "a start was not counted")
            for index in range(operations):
                for mode in ("before", "torn", "after"):
                    again = bytes(replay(flash, m.log, index, mode, chooser))
                    choices = []
                    for _ in range(5):
                        choice, again, _ = decide(again)
                        need(choice in (OLD, NEW), "cut while deciding gave choices", choice)
                        choices.append(choice)
                    need(choices[-1] == OLD and choices.count(NEW) <= 3 - starts,
                         "choices", used, starts, index, mode, choices)
            flash = m.image()


# --- Damaged flash ----------------------------------------------------------------

def damaged_journal(ctx):
    chooser = random.Random(11)
    base = staged(ctx)
    for case in range(60):
        flash = bytearray(base)
        kind = case % 4
        if kind == 0:       # no usable record at all
            put(flash, JOURNAL, chooser.randbytes(2 * PAGE))
        elif kind == 1:     # one flipped bit in the newest record
            at = JOURNAL - FLASH + 32 + chooser.randrange(32)
            flash[at] ^= 1 << chooser.randrange(8)
        elif kind == 2:     # a newer record that was never finished, with a dangerous state
            torn = bytearray(pack.record(3, active=1, previous_ok=1))
            torn[28:32] = chooser.choice((b"\xff" * 4, chooser.randbytes(4)))
            put(flash, JOURNAL + 64, torn)
        else:               # erased
            put(flash, JOURNAL, b"\xff" * 2 * PAGE)
        choice, _, m = decide(flash, case)
        need(choice == (NEW if kind == 2 else OLD), "kind", kind, choice)
        need(m.journal()["sequence"], "no valid record afterwards")
    # Only slot B is usable and the journal is gone.
    flash = bytearray(base)
    put(flash, JOURNAL, b"\xff" * 2 * PAGE)
    put(flash, SLOTS[0], b"\0" * PAGE)
    need(decide(flash)[0] == (1, False))


def damaged_images(ctx):
    chooser = random.Random(12)
    size = len(ctx.new.images[1])
    for case in range(24):
        flash = staged(ctx)
        at = SLOTS[1] - FLASH + (chooser.randrange(128) if case % 3 == 0 else PAGE + chooser.randrange(size))
        flash[at] ^= 1 << chooser.randrange(8)
        need(decide(flash)[0] == OLD, "started a damaged trial image", hex(at))
    flash = both(ctx)
    flash[SLOTS[0] + PAGE + 9000 - FLASH] ^= 1
    need(decide(flash)[0] == (1, False), "did not use the previous image")
    flash[SLOTS[1] + PAGE + 9000 - FLASH] ^= 1
    need(decide(flash)[0] == "loader", "both images are damaged")


def flash_that_refuses(ctx):
    """A trial start that cannot be counted must not happen."""
    for fault in ("flash_refuses", "flash_busy"):
        m = Rig(staged(ctx))
        setattr(m, fault, True)
        m.start()
        need(m.decide() == OLD and not m.causes, "stuck flash" if fault == "flash_busy" else "", m.launches, m.causes)


def handoff_state(ctx):
    from unicorn.arm_const import UC_ARM_REG_FAULTMASK, UC_ARM_REG_MSP, UC_ARM_REG_PRIMASK
    for flash, slot in ((installed(ctx.old), 0), (staged(ctx), 1)):
        _, _, m = decide(flash)
        need(m.uc.reg_read(UC_ARM_REG_PRIMASK) == 1 and m.uc.reg_read(UC_ARM_REG_FAULTMASK) == 0, "masks")
        need(m.uc.reg_read(UC_ARM_REG_MSP) == m.r32(SLOTS[slot] + PAGE), "stack")
        need(m.r32(0xE000ED08) == SLOTS[slot] + PAGE and m.r32(0xE000ED14) & 0x100 == 0, "core registers")


# --- USB and the factory loader -----------------------------------------------------

def usb_send(flash, image):
    import a8_loader_protocol as proto
    from a8_original import Loader
    loader = Loader(bytes(flash))
    need(loader.start() == "loader", "loader did not wait", loader.faults)
    proto.Transfer(image, loader.exchange).run()
    need(not any(0x0807D800 <= page < STATE for page in loader.erased + list(loader.programmed)), "saved pages")
    return loader.flash()


def usb_routes(ctx):
    """Stock to replacement, an update, back to stock, and to the replacement again."""
    import a8_original
    stock = a8_original.load_image()
    stock_app = stock[0x3800:0x3800 + 256552]
    saved = (stock[:0x3800], stock[0x7D800:0x7F800])

    def unchanged(flash):
        need((flash[:0x3800], flash[0x7D800:0x7F800]) == saved, "loader or saved pages changed")
    waiting = bytearray(stock)
    put(waiting, STATE, b"\0" * 4)
    flash = usb_send(waiting, ctx.old.usb())
    unchanged(flash)
    m = boot(flash)
    camera = Camera(m)
    camera.until_healthy()
    need(camera.send(ctx.new.headers[1], ctx.new.images[1])["code"] == "OK")
    need(camera.ask(ACTIVATE)["code"] == "OK" and camera.trial()["slot"] == 1)
    unchanged(m.image())

    flash, cycles = m.image(), 0        # power switched off early, again and again
    while (choice := decide(flash)) and choice[0] != "loader":
        flash, cycles = choice[1], cycles + 1
        need(cycles <= 17, "the loader is out of reach")
    flash = usb_send(choice[1], stock_app)
    unchanged(flash)
    need(flash[0x3800:0x3800 + len(stock_app)] == stock_app)
    loader = a8_original.Loader(flash)
    need(loader.start(10) == "application", "stock was not started")
    need(a8_original.StockApplication(flash).start(), "stock did not reach its scheduler")

    waiting = bytearray(flash)
    put(waiting, STATE, b"\0" * 4)
    flash = usb_send(waiting, ctx.old.usb())
    unchanged(flash)
    need(decide(flash)[0] == OLD, "stale update state survived a USB install")


def guard_page_across_stock(ctx):
    """The plain build's guard page while stock and then a replacement are installed."""
    import json
    import a8_original
    stock = a8_original.load_image()
    stock_app = stock[0x3800:0x3800 + 256552]
    plain = (ctx.directory / "plain/app.bin").read_bytes()
    names = json.loads((ctx.directory / "plain/names.json").read_text())
    page = slice(0x7D000, 0x7D800)
    waiting = bytearray(stock)
    put(waiting, STATE, b"\0" * 4)
    # The captured unit holds zeros here, not erased flash, so the guard must erase it first.
    need(waiting[page] in (b"\0" * PAGE, b"\xff" * PAGE), "stock keeps data in the guard page")

    flash, starts = usb_send(waiting, plain), 0
    while True:                         # the plain build returns to the loader by itself
        m = rig.board_model.Machine(flash, names)
        if m.boot(loader=True, power_loss=True) == "loader":
            break
        m.run(1.5)
        flash, starts = bytes(m.uc.mem_read(FLASH, 0x80000)), starts + 1
        need(starts <= 33, "the plain build never returned to the loader")
    used = flash[page]
    need(used not in (b"\0" * PAGE, b"\xff" * PAGE), "no marks were written")

    flash = usb_send(flash, stock_app)
    need(flash[page] == used, "the stock install changed the guard page")
    running = a8_original.StockApplication(flash)
    need(running.start() and running.flash()[page] == used, "stock changed the guard page")

    waiting = bytearray(flash)
    put(waiting, STATE, b"\0" * 4)
    # The same plain image again: old marks must not count against it.
    m = rig.board_model.Machine(usb_send(waiting, plain), names)
    need(m.boot(loader=True, power_loss=True) == "application")
    m.run(1.5)
    need(m.reset_cause is None and m.r32(STATE) == READY, "old marks counted against a new install", m.reset_cause)
    need(len(m.marks()) > len(used.rstrip(b"\xff")) // 4, "the start was not recorded")
    # The self-update image: it neither reads nor changes the page.
    flash = usb_send(waiting, ctx.old.usb())
    m = boot(flash)
    Camera(m).until_healthy()
    need(m.journal()["unfinished"] == 0 and m.image()[page] == used, "the first stage changed the guard page")


def second_transfer_before_restart(ctx):
    """The loader keeps the ready word when a transfer starts. The host must not do that."""
    import a8_loader_protocol as proto
    from a8_original import Loader, load_image
    waiting = bytearray(load_image())
    put(waiting, STATE, b"\0" * 4)
    loader = Loader(bytes(waiting))
    need(loader.start() == "loader")
    transfer = proto.Transfer(ctx.old.usb(), loader.exchange)
    transfer.run()
    need(loader.r32(STATE) == READY, "the transfer did not finish")
    try:
        transfer.begin()
    except proto.TransferError:
        pass
    else:
        raise AssertionError("the host began again before a restart")
    # Control: a host without that rule reaches the state that only SWD recovers.
    other = load_image()[0x3800:0x3800 + 0x4000]
    careless = proto.Transfer(other, loader.exchange)
    careless.begin()
    for _ in range(20):
        careless.send_block()
    flash = loader.flash()
    need(loader.r32(STATE) == READY and flash[0x3800:0x4000] == other[:PAGE] and flash[0x4000:0x4800] != other[PAGE:2 * PAGE],
         "the hazard is gone, so this rule can be reviewed")


def loader_refuses_slot_image(ctx):
    """A slot image at 0x08003800 would need SWD, so it must not install over USB."""
    import a8_loader_protocol as proto
    from a8_original import Loader, load_image
    waiting = bytearray(load_image())
    put(waiting, STATE, b"\0" * 4)
    for image in ctx.new.images:
        loader = Loader(bytes(waiting))
        loader.start()
        status = proto.parse_reply(loader.exchange(proto.begin_frame(len(image))), proto.CMD_BEGIN)
        for number in range((len(image) + 127) // 128):
            if status not in (proto.ST_OK, None):
                break
            block = image[128 * number:128 * number + 128]
            status = proto.parse_reply(loader.exchange(proto.data_frame(number, block)), proto.CMD_DATA)
        loader.exchange(proto.finish_frame(len(image), proto.byte_sum(image)))
        need(loader.r32(STATE) != READY, "the loader accepted a slot image")


# --- Camera side -------------------------------------------------------------------

def card_rules(ctx):
    m, _ = ready(ctx.old)
    good = ctx.new.package()
    text = pack.manifest(good)

    def refuse(expected, state, **change):
        with tempfile.TemporaryDirectory() as card:
            write_card(card, ctx.new, **change)
            sender = Sender(m, ctx.library)
            need(sender.run(card) == expected and result(card).get("state") == state, change.keys(), result(card))
            need(BEGIN not in sender.sent, "sent a refused package")
            sender.sent.clear()
            need(sender.run(card) in ("NOTHING_TO_DO", expected) and BEGIN not in sender.sent)
    refuse("REJECTED", "rejected", manifest=text.replace("install=yes", "install=no"))
    refuse("REJECTED", "rejected", manifest=text.replace("install=yes\n", ""))
    refuse("REJECTED", "rejected", manifest=text + "force=1\n")
    refuse("REJECTED", "rejected", manifest=text.replace("siyi_a8", "siyi_zr10"))
    refuse("REJECTED", "rejected", manifest=text.replace("A8GIMBAL.PKG", "../A8GIMBAL.PKG"))
    refuse("REJECTED", "rejected", manifest="")
    refuse("INTERRUPTED", "package_incomplete", package=good[:-4], manifest=text)
    refuse("REJECTED", "rejected", package=good[:-4])       # the right hash of a truncated package
    refuse("REJECTED", "rejected", package=good[:9000] + bytes([good[9000] ^ 1]) + good[9001:])
    need(all(entry[1] < SLOTS[0] for entry in m.log), "flash changed")

    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        sender.disarmed = lambda: False
        need(sender.run(card) == "INTERRUPTED" and BEGIN not in sender.sent, "sent while armed")
        need(result(card)["attempts"] == "0", result(card))
        sender.disarmed = lambda: True
        Path(card).chmod(0o555)
        need(sender.run(card) == "CARD_NOT_WRITABLE" and BEGIN not in sender.sent, "sent without a record")
        Path(card).chmod(0o755)
        # Each start of the camera is cut off in the middle. Three are allowed.
        for attempt in range(1, 4):
            sender.sent.clear()
            sender.disarmed = lambda: sender.sent.count(DATA) < 5
            need(sender.run(card) == "INTERRUPTED" and result(card)["attempts"] == str(attempt), result(card))
        sender.sent.clear()
        sender.disarmed = lambda: True
        need(sender.run(card) == "REJECTED" and result(card)["state"] == "gave_up", result(card))
        need(sender.run(card) == "NOTHING_TO_DO" and BEGIN not in sender.sent, "kept trying")
    m.sanity()


def silent_gimbal(ctx):
    """Stock firmware does not answer. Nothing is recorded, so a later USB install can go on."""
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        sender.to_camera = lambda data: b""
        need(sender.run(card) == "NO_UPDATER" and not result(card) and BEGIN not in sender.sent)


def camera_restarts(ctx):
    """The camera loses power during the transfer, and again before the trial starts."""
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        sender.disarmed = lambda: sender.sent.count(DATA) < 40
        need(sender.run(card) == "INTERRUPTED", result(card))

        checked = []

        def watch(data):
            checked.extend(r for r in rig.replies(data) if r["type"] == FINISH and r["code"] == "OK")
            return data
        sender.to_camera = watch
        sender.disarmed = lambda: not checked
        need(sender.run(card) == "INTERRUPTED" and result(card)["state"] == "interrupted", result(card))
        need(ACTIVATE not in sender.sent, "activated while armed")
        m.start(power_loss=True)
        need(m.decide() == OLD, "a trial started without the request for it")
        # Power fails on both sides once the trial is requested. The next start confirms it.
        m2, camera = ready(ctx.old)
        need(camera.send(ctx.new.headers[1], ctx.new.images[1])["code"] == "OK")
        need(camera.ask(ACTIVATE)["code"] == "OK")
        m2.start(power_loss=True)
        again = Sender(m2, ctx.library)
        need(again.run(card) == "INSTALLED", result(card))
    need(m2.journal()["active"] == 1, m2.journal())
    m.sanity()
    m2.sanity()


# --- Found by an independent review ------------------------------------------------

def misread_once(ctx, address):
    """One wrong bit in the first read of one word. Flash itself stays good."""
    m = Rig(installed(ctx.old))
    m.start()                           # through the loader, to the first stage
    state = {"n": 0}
    good = m.r32(address)

    def read(u, _access, a, size, _value, _):
        state["n"] += 1
        u.mem_write(address, struct.pack("<I", good ^ (1 << 9) if state["n"] == 1 else good))
    m.uc.hook_add(UC_HOOK_MEM_READ, read, begin=address, end=address + 3)
    choice = m.decide()
    need(state["n"] >= 1, "the word was never read")
    return m, choice


def one_misread_of_the_image(ctx):
    """A single transient read error must not need USB."""
    m, choice = misread_once(ctx, SLOTS[0] + PAGE + 0x4000)
    need(choice == OLD, "one wrong read of intact flash:", choice, "ready word", hex(m.r32(STATE)))


def one_misread_of_the_header(ctx):
    m, choice = misread_once(ctx, SLOTS[0] + 12)
    need(choice == OLD, "one wrong read of intact flash:", choice, "ready word", hex(m.r32(STATE)))


def no_erase_with_motors_on(ctx):
    """Marking a start healthy must not erase flash while the motors run."""
    # The stage leaves room in the page, so the application never needs an erase here.
    for used in (60, 61, 62, 63, 64, 125, 126, 127, 128):
        flash = installed(ctx.variant("motors"), b"".join(pack.record(n + 1) for n in range(used)))
        m = boot(flash)
        Camera(m).until_healthy()
        stage = [i for i, e in enumerate(m.log) if e[0] == "erase"]
        healthy = [i for i, e in enumerate(m.log) if e[0] == "write" and e[1] % 32 == 28]
        need(m.where == "A" and len(healthy) == 2, "no room for the healthy mark with", used, "records in use")
        need(not any(i > healthy[0] for i in stage), "journal page erased by the application with motors active,",
             used, "records in use")


def confirmed_image_can_be_updated(ctx):
    """An image that refuses every update must not be confirmed."""
    bad = ctx.variant("begin_broken")
    m = boot(staged(ctx, bad))
    camera = Camera(m)
    camera.trial()
    need(m.journal()["active"] == 0, "confirmed although BEGIN never works:",
         camera.ask(BEGIN, ctx.newer.headers[0])["code"], m.journal())


def late_hang_falls_back(ctx):
    """A confirmed image that hangs in every run must give way to the good previous one."""
    bad = ctx.variant("late_hang")
    flash = installed(ctx.old)
    put(flash, SLOTS[1], bad.slot_bytes(1))
    put(flash, JOURNAL, pack.record(1, active=1, previous_ok=1, result=1))
    m = boot(flash)
    m.advance(40)
    need(m.launches[-1] == OLD, "still on the bad image after", len(m.launches), "starts, causes", set(m.causes),
         "journal", m.journal())


def late_hang_is_not_confirmed_then_kept(ctx):
    bad = ctx.variant("late_hang")
    m = boot(staged(ctx, bad))
    Camera(m).trial()
    m.advance(30)
    need(m.journal()["active"] == 0, "confirmed, then", m.causes.count("watchdog"), "watchdog resets, no fallback")


def power_cycles_reach_the_loader_from_any_image(ctx):
    """Also for an image that marks itself healthy as soon as it starts."""
    flash = installed(ctx.variant("eager_broken"))
    for _cycle in range(24):
        m = boot(flash)
        if m.where != "loader":
            m.advance(8, lambda m: m.where in ("A", "B", "loader"))     # the first stage takes a second
            m.advance(0.8)
        flash = m.image()
        if m.where == "loader":
            return
    need(False, "24 cycles of 0.8 s and not in the loader; BEGIN answers",
         Camera(m).ask(BEGIN, ctx.new.headers[1])["code"])


def arming_after_finish_releases_the_gimbal(ctx):
    """Arming between the check and the trial must leave a working gimbal, now and after a restart."""
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        done = []

        def watch(data):
            done.extend(r for r in rig.replies(data) if r["type"] == FINISH and r["code"] == "OK")
            return data
        sender.to_camera, sender.disarmed = watch, lambda: not done
        need(sender.run(card) == "INTERRUPTED")
        session = Camera(m).ask(QUERY)["session"]
        m.start(power_loss=True)        # a supply dip in flight
        m.decide()
        need(session == 0 and not m.launches[-1][1], "armed: session still open (motors held off):", session != 0,
             "- next start is a trial with motors off:", m.launches[-1])


def last_attempt_result_is_true(ctx):
    """The card must not say 'gave up' when the image is installed afterwards."""
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        done = []

        def watch(data):
            done.extend(r for r in rig.replies(data) if r["type"] == FINISH and r["code"] == "OK")
            return data
        sender.to_camera = watch
        for _ in range(3):
            done.clear()
            sender.disarmed = lambda: not done
            sender.run(card)
        sender.disarmed = lambda: True
        sender.run(card)
        m.start(power_loss=True)
        sender.run(card)
        sender.run(card)
        need((result(card)["state"] == "installed") == (m.where == "B"), result(card), "but runs", m.where)


def camera_cut_inside_a_block(ctx):
    """The camera loses power inside a block. Its next start must find the gimbal and finish."""
    m, camera = ready(ctx.old)
    header, data = ctx.new.headers[1], ctx.new.images[1]
    camera.ask(BEGIN, header)
    blocks = camera.blocks(header, data)
    camera.ask(DATA, blocks[0])
    camera.raw(rig.frame(DATA, blocks[1], 9)[:40], 0.05)
    m.advance(0.1)
    need(camera.ask(QUERY), "the first request after the cut was swallowed")
    camera.raw(rig.frame(DATA, blocks[1], 9)[:40], 0.05)
    m.advance(20)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        outcome = Sender(m, ctx.library).run(card)
        need(outcome == "INSTALLED", "20 s later the sender reports", outcome, "while the image still runs in",
             m.where)


class Worn(Rig):
    """The journal pages no longer program or erase. The rest of flash is good."""

    def _flash_write(self, u, access, a, size, value, _):
        self.flash_refuses = JOURNAL <= a < SLOTS[0]
        super()._flash_write(u, access, a, size, value, _)

    def _erase(self):
        self.flash_refuses = JOURNAL <= self.r32(0x40022014) < SLOTS[0]
        super()._erase()


def crash_with_worn_journal_reaches_usb(ctx):
    """Worn journal pages and an image that crashes: the unit must still be recoverable over USB."""
    m = Worn(installed(ctx.variant("crash")))
    m.start()
    need(m.advance(40) == "loader", "restarted", len(m.launches), "times, the crash count is never kept, ready word",
         hex(m.r32(STATE)))


def lost_journal_keeps_the_confirmed_image(ctx):
    """Both journal pages bad: must not run the image that failed before without a trial."""
    bad = ctx.variant("sick")
    flash = installed(ctx.old)
    put(flash, SLOTS[0], bad.slot_bytes(0))
    put(flash, SLOTS[1], ctx.new.slot_bytes(1, confirmed=2))
    put(flash, JOURNAL, b"\0" * 2 * PAGE)
    choice, _, _ = decide(flash)
    need(choice == (1, False), "chose the rejected image in slot A, not as a trial:", choice)


def package_copied_again_is_installed(ctx):
    """A card pulled during the copy has a short package. Copying it again must work."""
    m, _ = ready(ctx.old)
    good = ctx.new.package()
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new, package=good[:20000], manifest=pack.manifest(good))
        first = Sender(m, ctx.library).run(card)
        write_card(card, ctx.new)
        second = Sender(m, ctx.library).run(card)
        need(second == "INSTALLED", "short copy:", first, "- complete copy:", second, result(card))


def card_moved_to_a_second_gimbal_installs(ctx):
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        outcomes = []
        for _ in range(2):
            m, _ = ready(ctx.old)
            m.unit = 1 + len(outcomes)
            m.w32(0x1FFFF7F0, m.unit)
            outcomes.append(Sender(m, ctx.library).run(card))
        need(outcomes == ["INSTALLED"] * 2, outcomes, "second gimbal still runs", m.where)


def two_senders(ctx):
    """A second sender with another package must not mix images."""
    m, camera = ready(ctx.old)
    a, b = ctx.new, ctx.newer
    camera.ask(BEGIN, a.headers[1])
    for block in camera.blocks(a.headers[1], a.images[1])[:20]:
        camera.ask(DATA, block)
    camera.ask(BEGIN, b.headers[1])
    for block in camera.blocks(a.headers[1], a.images[1])[20:22]:
        need(camera.ask(DATA, block)["code"] == "NO_SESSION")
    need(camera.send(b.headers[1], b.images[1])["code"] == "OK")
    camera.ask(ACTIVATE)
    need(camera.trial()["build"] == b.id)
    m.sanity()


def one_misread_of_the_journal(ctx):
    """Believing an older record would run an image that was replaced."""
    m = Rig(both(ctx, active=1))
    m.start()
    address, state = JOURNAL + 32 + 8, {"n": 0}
    good = m.r32(address)

    def read(u, _access, _a, _size, _value, _):
        state["n"] += 1
        u.mem_write(address, struct.pack("<I", good ^ 1 if state["n"] == 1 else good))
    m.uc.hook_add(UC_HOOK_MEM_READ, read, begin=address, end=address + 3)
    need(m.decide() == (1, False) and state["n"] > 1, m.launches)


def fallback_after_eight_unfinished_starts(ctx):
    flash, choices = both(ctx), []
    for _ in range(9):
        choice, flash, m = decide(flash)
        choices.append(choice)
    need(choices == [OLD] * 8 + [(1, False)], choices)
    need(flash[SLOTS[0] + 136 - FLASH:][:4] != b"\xff" * 4, "the failed image is not marked")
    flash = bytearray(flash)
    put(flash, JOURNAL, b"\0" * 2 * PAGE)          # the marks still name the right image
    need(decide(flash)[0] == (1, False), "the failed image came back with the journal lost")


def checked_image_waits_for_the_request(ctx):
    """The camera dies after the check. The gimbal is released and keeps its image."""
    m, camera = ready(ctx.old)
    need(camera.send(ctx.new.headers[1], ctx.new.images[1])["code"] == "OK")
    m.advance(1.5)
    need(camera.ask(QUERY)["session"] == 0, "the session never ends")
    need(camera.ask(ACTIVATE)["code"] == "NO_SESSION")
    m.start(power_loss=True)
    need(m.decide() == OLD, m.launches)
    m.sanity()


def long_run_forgives_crashes(ctx):
    for motors in (False, True):
        build = ctx.variant("motors") if motors else ctx.old
        flash = installed(build, b"".join(pack.record(n + 1, failures=2) for n in range(60)))
        m = boot(flash)
        Camera(m).until_healthy()
        need(m.journal()["failures"] == 2, "forgiven too early")
        writes = len(m.log)
        m.advance(2)
        need(m.journal()["failures"] == 0 and not m.causes, m.journal())
        need(not any(e[0] == "erase" for e in m.log[writes:]), "erased a page")


# --- Gaps that the review's mutations showed ------------------------------------------

def driving_trial(ctx):
    build = ctx.variant("driving")
    m = boot(staged(ctx, build))
    m.advance(5, lambda m: m.where == "B")
    return m


def demand(m):
    """Open the bench gate and ask for voltage, as a debugger would."""
    for i in range(3):
        m.w32(m.symbol("motor_bench_demand_v") + 4 * i, 0x3F800000)
    m.w32(m.symbol("motor_bench_permits"), 15)
    m.w32(m.symbol("motor_bench_request"), 0)
    m.advance(0.005)
    m.w32(m.symbol("motor_bench_deadline"), m.r32(m.symbol("ticks")) + 400000)
    m.w32(m.symbol("motor_bench_request"), 1)
    m.advance(0.01)
    state = m.motors()
    return "released" if state == "off" else state


def motors_held_during_trial(ctx):
    m = driving_trial(ctx)
    camera = Camera(m)
    m.advance(0.2)
    for _ in range(3):
        need(demand(m) == "released", "motors driven during a trial")
        m.advance(0.15)
    need(m.where == "B" and camera.ask(QUERY)["trial"], "the trial ended too early for this test")
    need(camera.trial(), "not confirmed")
    need(demand(m) == "driven", "the hold never ends")


def motors_that_start_during_begin(ctx):
    """The sensor interrupt may start the motors after the check and before the first erase."""
    m, camera = ready(ctx.variant("driving"))
    stuck, armed = m.symbol("test_stuck"), [True]

    def started(u, *_):
        if armed and u.reg_read(UC_ARM_REG_PC) >= SLOTS[0]:
            armed.clear()
            m.w32(stuck, 1)
    hook = m.uc.hook_add(UC_HOOK_MEM_READ, started, begin=JOURNAL, end=JOURNAL + 2 * PAGE - 1)
    writes = len(m.log)
    need(camera.ask(BEGIN, ctx.new.headers[1])["code"] == "MOTORS_ACTIVE" and not armed, "began with motors on")
    m.uc.hook_del(hook)
    need(len(m.log) == writes, "changed flash with motors on")
    m.w32(stuck, 0)
    need(demand(m) == "driven", "the hold stayed after a refused request")


def motors_held_during_transfer(ctx):
    m, camera = ready(ctx.variant("driving"))
    need(demand(m) == "driven", "the test driver does not drive")
    need(camera.ask(BEGIN, ctx.new.headers[1])["code"] == "MOTORS_ACTIVE")
    m.start()                                       # released again
    camera.until_healthy()
    header, image = ctx.new.headers[1], ctx.new.images[1]
    blocks = camera.blocks(header, image)
    need(camera.ask(BEGIN, header)["code"] == "OK")
    for block in blocks[:3]:
        need(demand(m) == "released", "motors driven during a transfer")
        need(camera.ask(DATA, block)["code"] == "OK")
    m.w32(m.symbol("test_stuck"), 1)                # a driver that cannot be switched off
    writes = len(m.log)
    need(camera.ask(DATA, blocks[3])["code"] == "MOTORS_ACTIVE" and len(m.log) == writes, "wrote with motors on")
    m.w32(m.symbol("test_stuck"), 0)
    for block in blocks[3:]:
        need(camera.ask(DATA, block)["code"] == "OK")
    need(camera.finish(header)["code"] == "OK")
    need(demand(m) == "released", "motors driven before the trial")
    m.w32(m.symbol("test_stuck"), 1)
    need(camera.ask(ACTIVATE)["code"] == "MOTORS_ACTIVE" and m.journal()["candidate"] == pack.NO_SLOT, "activated")
    m.w32(m.symbol("test_stuck"), 0)
    need(camera.ask(ACTIVATE)["code"] == "OK")
    m.sanity()


def outputs_off_at_restart(ctx):
    """The heater stays locked in this build, so the test switches its pin on."""
    m, camera = ready(ctx.old)
    need(camera.send(ctx.new.headers[1], ctx.new.images[1])["code"] == "OK")
    need(camera.ask(ACTIVATE)["code"] == "OK")
    seen = []

    def heater(m):
        if m.reset_cause is None:
            config = m.r32(0x40010C00)
            m.w32(0x40010C00, config & ~(15 << 24) | 3 << 24)
            m.w32(0x40010C0C, m.r32(0x40010C0C) | 1 << 6)
            seen.append(m.heater_on())
        return False
    need(m.run(0.3, heater) == "software", "no restart")
    need(seen and min(seen) > 0, "the heater was never on, so this shows nothing")
    need(not m.heater_on() and m.motors() == "released", "outputs on at the restart", m.heater_on())


def abort_ends_a_checked_session(ctx):
    m, camera = ready(ctx.old)
    header, image = ctx.new.headers[1], ctx.new.images[1]
    need(camera.send(header, image)["code"] == "OK")
    need(camera.ask(ABORT)["session"] == 0 and camera.ask(ACTIVATE)["code"] == "NO_SESSION", "ABORT was ignored")
    need(camera.send(header, image)["code"] == "OK")
    need(camera.ask(ACTIVATE)["code"] == "OK")
    answer = camera.ask(ABORT)
    need(answer is None or answer["session"] != 0, "ABORT released the motors after the decision")


def torn_record_needs_its_crc(ctx):
    """Power fails while BEGIN's record is written: one state word is torn and the rest is blank.

    Magic, sequence and ranges look right. Only the last two words tell. With the CRC ignored
    and the inverse written, the record would select the other slot.
    """
    flash = both(ctx)
    for active, inverse, choice in ((1, True, OLD), (0, True, OLD), (1, False, OLD)):
        record = bytearray(pack.record(3, active=active))
        record[12:] = b"\xff" * 20
        if inverse:         # a weak state word that settled after the record was complete
            record = bytearray(pack.record(3, active=0))
            record[8] |= active
            if active == 0:
                record[9] ^= 0xFE   # candidate 1: a trial nobody asked for
        put(flash, JOURNAL + 64, record)
        need(decide(flash)[0] == choice, "a damaged record was believed", active, inverse)


def faults_in_single_flash_operations(ctx):
    header = ctx.new.headers[1]

    def journal(_kind, address):
        return JOURNAL <= address < SLOTS[0]
    # BEGIN must retire the previous image in the journal before it erases that image.
    m, camera = ready(ctx.old)
    m.refuse = journal
    need(camera.ask(BEGIN, header)["code"] == "FLASH_FAILED", "began without a record")
    need(not any(e[0] == "erase" and e[1] >= SLOTS[0] for e in m.log), "erased the previous image")
    # A page that does not erase.
    m.refuse = lambda kind, address: kind == "erase" and address == SLOTS[1]
    put_header = bytes(128)
    m.uc.mem_write(SLOTS[1], put_header)
    need(camera.ask(BEGIN, header)["code"] == "FLASH_FAILED", "a failed erase was not noticed")
    # An erase that works at the second try is enough.
    tries = []
    m.refuse = lambda kind, address: kind == "erase" and address == SLOTS[1] and (tries.append(0) or len(tries) == 1)
    need(camera.ask(BEGIN, header)["code"] == "OK", "one failed erase ended the update")
    blocks = camera.blocks(header, ctx.new.images[1])
    need(camera.ask(DATA, blocks[0])["code"] == "OK")
    # A word that is not blank before it is written.
    m.w32(SLOTS[1] + PAGE + 128 + 8, 0x12345678)
    need(camera.ask(DATA, blocks[1])["code"] == "FLASH_FAILED", "wrote over a used word")
    # With no session open, the running code cannot change a slot.
    writes = len(m.log)
    need(m.call("flash_erase", SLOTS[1]) == 0 and len(m.log) == writes, "a closed slot was erased")
    m.sanity()


def confirmation_that_cannot_be_recorded(ctx):
    m = boot(staged(ctx))
    m.advance(5, lambda m: m.where == "B")
    m.refuse = lambda _kind, address: JOURNAL <= address < SLOTS[0]
    Camera(m).trial(25)
    need(m.launches[-1] == OLD and m.causes == ["software"], "runs on without a record", m.launches, m.causes)


def last_resort_overwrites_the_ready_word(ctx):
    flash = installed(ctx.old)
    put(flash, SLOTS[0], b"\0" * PAGE)
    m = Rig(flash)
    m.refuse = lambda kind, address: kind == "erase" and address == STATE
    m.start()
    need(m.decide() == "loader" and m.r32(STATE) != READY, "the loader cannot be reached")
    # A new page whose first record cannot be written.
    full = both(ctx)
    put(full, JOURNAL, b"".join(pack.record(n + 1, previous_ok=1) for n in range(64)))
    m = Rig(full)
    m.refuse = lambda kind, address: kind == "write" and address < JOURNAL + PAGE + 32 and address >= JOURNAL + PAGE
    m.start()
    need(m.decide() == OLD and m.journal()["unfinished"] == 1, "one bad word stopped the journal", m.journal())
    # A confirmed image still starts if nothing can be recorded.
    m = Rig(both(ctx))
    m.flash_refuses = True
    m.start()
    need(m.decide() == OLD, "a confirmed image needs a working journal")


def watchdog_is_fed_around_long_work(ctx):
    """The stage against the loader's 5 s, the receiver against 0.1 s."""
    feeds = []

    def fed(_u, _access, _a, _size, value, _):
        if value == 0xAAAA:
            feeds.append(m.time)
    m = Rig(both(ctx, active=1))
    m.start()
    m.uc.hook_add(UC_HOOK_MEM_WRITE, fed, begin=0x40003000, end=0x40003003)
    need(m.decide() == (1, False))
    need(len(feeds) >= len(ctx.new.images[1]) // PAGE, "the stage feeds only", len(feeds), "times")
    # The page change in BEGIN takes one erase, and the slot header needs another.
    m = boot(installed(ctx.old))
    m.uc.hook_add(UC_HOOK_MEM_WRITE, fed, begin=0x40003000, end=0x40003003)
    camera, ages = Camera(m), []
    camera.until_healthy()
    page = bytes(m.uc.mem_read(JOURNAL, PAGE))
    used = next(i for i in range(0, PAGE, 32) if page[i:i + 4] == b"\xff" * 4)
    m.uc.mem_write(JOURNAL + used, bytes(PAGE - used))
    m.refuse = lambda kind, address: bool(kind == "erase" and address >= SLOTS[0] and ages.append(m.time - feeds[-1]))
    need(camera.ask(BEGIN, ctx.new.headers[1])["code"] == "OK")
    need(ages[0] < 21000, "the erases in BEGIN share one feed", ages)
    ages.clear()
    for n, block in enumerate(camera.blocks(ctx.new.headers[1], ctx.new.images[1])[:16 * 9 + 1]):
        m.advance(0.0011 * (n % 7))
        need(camera.ask(DATA, block)["code"] == "OK")
    need(len(ages) == 10 and max(ages) < 20500, "a page erase without a feed just before it", ages)


def probe_before_healthy_does_not_count(ctx):
    m = boot(staged(ctx))
    m.advance(5, lambda m: m.where == "B")
    camera = Camera(m)
    camera.until_answer()
    probe = pack.slot_header(bytes(0x204), 0, ctx.new.id, "")
    answer = camera.ask(BEGIN, probe)
    need(answer["code"] == "ALREADY_RUNNING" and answer["healthy"] == 0, answer)
    m.advance(2)
    need(m.journal()["candidate"] == 1 and m.journal()["active"] == 0, "confirmed without a probe while healthy")


def counts_follow_the_right_image(ctx):
    flash = staged(ctx)
    put(flash, JOURNAL, pack.record(1) + pack.record(2, candidate=1, unfinished=2, crashes=1, failures=1))
    m = boot(flash)
    camera = Camera(m)
    m.advance(5, lambda m: m.where == "B")
    m.advance(1)
    need(camera.ask(QUERY)["healthy"] and m.journal()["unfinished"] == 2, "the trial cleared the other image's count")
    need(camera.trial(), "not confirmed")
    j = m.journal()
    need((j["active"], j["previous_ok"], j["crashes"], j["unfinished"], j["failures"]) == (1, 1, 0, 0, 0), j)
    need(m.r32(SLOTS[1] + 128) ^ m.r32(SLOTS[1] + 132) == 0xFFFFFFFF, "the confirmed slot is not marked")
    camera.until_healthy()
    need(camera.ask(BEGIN, ctx.newer.headers[0])["code"] == "OK" and m.journal()["previous_ok"] == 0, m.journal())


def missing_handoff_is_a_trial(ctx):
    m = Rig(staged(ctx))
    m.start()
    need(m.decide() == NEW)
    m.w32(0x200104C0, 0)
    camera = Camera(m)
    camera.until_answer()
    need(camera.ask(QUERY)["trial"] == 1, "without a handoff the image believes it is confirmed")


def no_erase_by_an_application_that_drives(ctx):
    """Even if the rest of the journal page turns out to be unusable after the start."""
    m = Rig(installed(ctx.variant("motors"), pack.record(1)))
    m.start()
    need(m.decide() == OLD)
    m.uc.mem_write(JOURNAL + 64, bytes(PAGE - 64))
    writes = len(m.log)
    m.advance(1.5)
    need(m.where == "A" and not any(e[0] == "erase" for e in m.log[writes:]), "erased a page with motors active")


def stale_supply_reading(ctx):
    m, camera = ready(ctx.old)
    m.adc_hang = True
    m.advance(0.4)
    need(camera.ask(BEGIN, ctx.new.headers[1])["code"] == "LOW_SUPPLY", "believed an old supply reading")


def one_fault_is_counted_once(ctx):
    m = Rig(both(ctx))
    m.start()
    need(m.decide() == OLD)
    m.w32(0x20010408, 0x0FA17ED5)           # the application's fault handler ended this run
    for _ in range(4):
        m.start(power_loss=False)
        need(m.decide() == OLD, "one fault led to a fallback")
    need(m.journal()["crashes"] == 1, m.journal())
    need(m.r32(0x200104C0 + 12) == 1, "RAM was kept")
    m.start(power_loss=True)
    need(m.decide() == OLD and m.r32(0x200104C0 + 12) == 0, "RAM was not kept")


def flash_reads_tolerate_bus_faults(ctx):
    """A half-written word may raise a bus fault, so each read of slots and journal must ignore one."""
    m, bad, reads = Rig(both(ctx)), set(), []

    def read(u, _access, a, _size, _value, _):
        pc = u.reg_read(UC_ARM_REG_PC)
        if pack.STAGE <= pc < JOURNAL:
            reads.append(a)
            if not m.r32(0xE000ED14) & 0x100 or not u.reg_read(UC_ARM_REG_FAULTMASK) & 1:
                bad.add(hex(a))
    m.start()
    m.uc.hook_add(UC_HOOK_MEM_READ, read, begin=JOURNAL, end=SLOTS[0] + 3 * PAGE)
    need(m.decide() == OLD and len(reads) > 1000)
    bad -= {hex(SLOTS[0] + PAGE), hex(SLOTS[0] + PAGE + 4)}     # the launch, after the check
    need(not bad, "unprotected reads", sorted(bad)[:5])


def late_status_is_not_believed(ctx):
    """An old answer that arrives after the restart must not end the wait for the trial."""
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        kept = {}

        def late(data):
            found = rig.replies(data)
            if found and found[0]["type"] == QUERY:
                kept.setdefault("old", data)
            if ACTIVATE in sender.sent and sender.sent[-1] == QUERY and "used" not in kept:
                kept["used"] = True
                return kept["old"]
            return data
        sender.to_camera = late
        need(sender.run(card) == "INSTALLED" and "used" in kept, result(card))


def card_that_loses_writes(ctx):
    m, _ = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        flag = ctypes.c_int.in_dll(sender.library, "test_card_loses_data")
        flag.value = 1
        try:
            outcome = sender.run(card)
        finally:
            flag.value = 0
        need(outcome == "CARD_NOT_WRITABLE" and BEGIN not in sender.sent, "sent without a kept record", outcome)


def package_of_two_builds(ctx):
    m, _ = ready(ctx.old)
    a, b = ctx.new, ctx.newer
    data = pack.with_crc(struct.pack("<III", 0x31504741, pack.BOARD, 2)) + (
        a.headers[0] + a.images[0] + b.headers[1] + b.images[1])
    with tempfile.TemporaryDirectory() as card:
        write_card(card, a, package=data)
        sender = Sender(m, ctx.library)
        need(sender.run(card) == "REJECTED" and BEGIN not in sender.sent, result(card))


def arming_during_a_transfer_ends_it_at_once(ctx):
    m, camera = ready(ctx.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, ctx.new)
        sender = Sender(m, ctx.library)
        sender.disarmed = lambda: sender.sent.count(DATA) < 5
        need(sender.run(card) == "INTERRUPTED", result(card))
    need(camera.ask(QUERY)["session"] == 0, "the gimbal waits for its own timeout")
