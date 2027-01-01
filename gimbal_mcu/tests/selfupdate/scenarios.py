"""What must hold for updates from the microSD card. Each scenario raises on failure."""
import ctypes
import hashlib
import random
import struct
import tempfile
from pathlib import Path

import rig
from rig import (ACTIVATE, BEGIN, DATA, FINISH, FLASH, JOURNAL, PAGE, QUERY, READY, SLOTS, STATE, Camera, Rig,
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


def staged(ctx, build=None):
    """Flash with a checked image waiting for its first trial start."""
    flash = installed(ctx.old)
    put(flash, SLOTS[1], (build or ctx.new).slot_bytes(1))
    put(flash, JOURNAL, pack.record(1) + pack.record(2, candidate=1))
    return flash


def both(ctx, **journal):
    """Old image active, new image as the confirmed previous one."""
    flash = staged(ctx)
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
        need(result(card)["state"] == "installed" and len(result(card)) == 4, result(card))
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
        need(camera.raw(bytes(damaged), 0.05) == b"", "answered a damaged block")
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
    for change in ((0, 0x20010800), (0, 0x20000004), (4, SLOTS[0] + PAGE + 0x301), (60, 0), (0x200, 0x732E)):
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
    m.advance(0.6)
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
    m.advance(0.6)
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
    guard = 0x0807D000
    need(f"MARK_PAGE = 0x{guard:08X}" in registers and f"STATE_PAGE = 0x{STATE:08X}" in registers, "pages moved")
    regions = [("loader", FLASH, 0x3800), ("stage", pack.STAGE, pack.STAGE_SIZE), ("journal", JOURNAL, 2 * PAGE),
               ("slot A", SLOTS[0], pack.SLOT_SIZE), ("slot B", SLOTS[1], pack.SLOT_SIZE),
               ("spare", 0x0807C800, PAGE), ("guard", guard, PAGE), ("calibration", 0x0807D800, 4 * PAGE),
               ("loader state", STATE, PAGE)]
    for (name, base, size), following in zip(regions, [r[1] for r in regions[1:]] + [0x08080000]):
        need(base % PAGE == 0 and base + size == following, name, "overlaps or leaves a gap")
    header = (rig.ROOT / "gimbal_mcu/selfupdate/format.h").read_text()
    need(re.search(r"SLOT_SIZE = 118 \* PAGE", header) and "WINDOW_END = 0x0807D000" in header, "format.h differs")
    need(SLOTS[0] + PAGE + pack.IMAGE_MAX == SLOTS[1], "slot size")
    # The largest image the package tool accepts ends before the spare page.
    need(SLOTS[1] + PAGE + pack.IMAGE_MAX == 0x0807C800)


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
    elif index == confirmed_at and mode == "after":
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


def power_cuts(ctx, share=0, shares=1, every=160, seeds=1):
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
        need(starts < 20, "the plain build never returned to the loader")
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
    refuse("REJECTED", "rejected", package=good[:-4], manifest=text)
    refuse("REJECTED", "rejected", package=good[:-4])       # the right hash of a truncated package
    refuse("REJECTED", "rejected", package=good[:9000] + b"\0" + good[9001:])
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
        need(sender.run(card) == "INTERRUPTED" and result(card)["state"] == "trial", result(card))
        m.start(power_loss=True)
        need(sender.run(card) == "INSTALLED" and sender.sent.count(BEGIN) == 2, result(card), sender.sent.count(BEGIN))
    need(m.journal()["active"] == 1, m.journal())
    m.sanity()
