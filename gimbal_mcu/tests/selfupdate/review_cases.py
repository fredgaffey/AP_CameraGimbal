"""Independent review of the self-update design. Each case states what should hold.

review_cases.py [NAME ...]     needs the builds that run.py makes (run any scenario first)
A case that fails shows a defect or a limit that docs/self-update.md does not state.
"""
import struct
import sys
import tempfile
import time
import traceback

from unicorn import UC_HOOK_MEM_READ

import rig
import run
import scenarios as s
from rig import (ACTIVATE, BEGIN, DATA, FINISH, FLASH, JOURNAL, PAGE, QUERY, READY, SLOTS, STATE, Camera, Rig, Sender,
                 installed, pack, put, result, write_card)

MAIN, RECEIVER, BOARD_MOTOR = run.MAIN, run.RECEIVER, "boards/siyi_a8/motor.cpp"
CTX = run.Context()
NEED = s.need


def image(name, *changes):
    out = run.WORK / "review" / name
    if not (out / "slot_b/app.bin").exists():
        rig.build_tree(out, *changes, base=run.WORK / "normal/old")
    return rig.Build(out)


def begin_broken():
    """Runs and answers queries, but its update path is broken."""
    return image("begin_broken", (RECEIVER, "    if (!header_ok(header, spare_slot())) {", "    if (true) {"))


def late_hang():
    """Healthy, then hangs with interrupts off 1.5 s after the start."""
    return image("late_hang", (MAIN, "        main_passes = main_passes + 1;\n", "        main_passes = main_passes + 1;\n"
                               "        if (time_us() > 1500000) {\n            __asm volatile(\"cpsid i\");\n"
                               "            for (;;) {\n            }\n        }\n"))


def eager_broken():
    """Marks itself healthy at once, and its update path is broken."""
    return image("eager_broken", (MAIN, "    clock_init();\n", "    boot_guard_mark_healthy(false);\n    clock_init();\n"),
                 (RECEIVER, "    if (!header_ok(header, spare_slot())) {", "    if (true) {"))


def misread_once(address):
    """One wrong bit in the first read of one word. Flash itself stays good."""
    m = Rig(installed(CTX.old))
    m.start()                           # through the loader, to the first stage
    state = {"n": 0}
    good = m.r32(address)

    def read(u, _access, a, size, _value, _):
        state["n"] += 1
        u.mem_write(address, struct.pack("<I", good ^ (1 << 9) if state["n"] == 1 else good))
    m.uc.hook_add(UC_HOOK_MEM_READ, read, begin=address, end=address + 3)
    choice = m.decide()
    NEED(state["n"] >= 1, "the word was never read")
    return m, choice


def one_misread_of_the_image():
    """A single transient read error must not need USB."""
    m, choice = misread_once(SLOTS[0] + PAGE + 0x4000)
    NEED(choice == s.OLD, "one wrong read of intact flash:", choice, "ready word", hex(m.r32(STATE)))


def one_misread_of_the_header():
    m, choice = misread_once(SLOTS[0] + 12)
    NEED(choice == s.OLD, "one wrong read of intact flash:", choice, "ready word", hex(m.r32(STATE)))


def no_erase_with_motors_on():
    """Marking a start healthy must not erase flash while the motors run."""
    for used in range(60, 66):
        flash = installed(CTX.variant("motors"), b"".join(pack.record(n + 1) for n in range(used)))
        m = s.boot(flash)
        m.advance(1.2)
        stage = [i for i, e in enumerate(m.log) if e[0] == "erase"]
        healthy = [i for i, e in enumerate(m.log) if e[0] == "write" and e[1] % 32 == 28]
        NEED(m.where == "A" and len(healthy) == 2, used, m.where, len(healthy))
        NEED(not any(i > healthy[0] for i in stage), "journal page erased by the application with motors active,",
             used, "records in use")


def confirmed_image_can_be_updated():
    """docs: 'The query proves that the new image can itself be updated.'"""
    bad = begin_broken()
    m = s.boot(s.staged(CTX, bad))
    camera = Camera(m)
    camera.trial()
    NEED(m.journal()["active"] == 0, "confirmed although BEGIN never works:",
         camera.ask(BEGIN, CTX.newer.headers[0])["code"], m.journal())


def late_hang_falls_back():
    """A confirmed image that hangs in every run must give way to the good previous one."""
    bad = late_hang()
    flash = installed(CTX.old)
    put(flash, SLOTS[1], bad.slot_bytes(1))
    put(flash, JOURNAL, pack.record(1, active=1, previous_ok=1, result=1))
    m = s.boot(flash)
    m.advance(40)
    NEED(m.launches[-1] == s.OLD, "still on the bad image after", len(m.launches), "starts, causes", set(m.causes),
         "journal", m.journal())


def late_hang_is_not_confirmed_then_kept():
    bad = late_hang()
    m = s.boot(s.staged(CTX, bad))
    Camera(m).trial()
    m.advance(30)
    NEED(m.journal()["active"] == 0, "confirmed, then", m.causes.count("watchdog"), "watchdog resets, no fallback")


def power_cycles_reach_the_loader_from_any_image():
    """docs: 'Sixteen short power cycles therefore always reach the loader, whatever the application does.'"""
    flash = installed(eager_broken())
    for _cycle in range(24):
        m = s.boot(flash)
        if m.where != "loader":
            m.advance(0.8)
        flash = m.image()
        if m.where == "loader":
            return
    NEED(False, "24 cycles of 0.8 s and not in the loader; BEGIN answers",
         Camera(m).ask(BEGIN, CTX.new.headers[1])["code"])


def arming_after_finish_releases_the_gimbal():
    """Arming between the check and the trial must leave a working gimbal, now and after a restart."""
    m, _ = s.ready(CTX.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, CTX.new)
        sender = Sender(m, CTX.library)
        done = []

        def watch(data):
            done.extend(r for r in rig.replies(data) if r["type"] == FINISH and r["code"] == "OK")
            return data
        sender.to_camera, sender.disarmed = watch, lambda: not done
        NEED(sender.run(card) == "INTERRUPTED")
        m.advance(5)
        session = Camera(m).ask(QUERY)["session"]
        m.start(power_loss=True)        # a supply dip in flight
        m.decide()
        NEED(session == 0 and not m.launches[-1][1], "armed: session still open (motors held off):", session != 0,
             "- next start is a trial with motors off:", m.launches[-1])


def last_attempt_result_is_true():
    """The card must not say 'gave up' when the image is installed afterwards."""
    m, _ = s.ready(CTX.old)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, CTX.new)
        sender = Sender(m, CTX.library)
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
        NEED((result(card)["state"] == "installed") == (m.where == "B"), result(card), "but runs", m.where)


def camera_cut_inside_a_block():
    """The camera loses power inside a block. Its next start must find the gimbal and finish."""
    m, camera = s.ready(CTX.old)
    header, data = CTX.new.headers[1], CTX.new.images[1]
    camera.ask(BEGIN, header)
    blocks = camera.blocks(header, data)
    camera.ask(DATA, blocks[0])
    camera.raw(rig.frame(DATA, blocks[1], 9)[:40], 0.05)
    m.advance(20)
    with tempfile.TemporaryDirectory() as card:
        write_card(card, CTX.new)
        outcome = Sender(m, CTX.library).run(card)
        NEED(outcome == "INSTALLED", "20 s later the sender reports", outcome, "while the image still runs in",
             m.where)


class Worn(Rig):
    """The journal pages no longer program or erase. The rest of flash is good."""

    def _flash_write(self, u, access, a, size, value, _):
        self.flash_refuses = JOURNAL <= a < SLOTS[0]
        super()._flash_write(u, access, a, size, value, _)

    def _erase(self):
        self.flash_refuses = JOURNAL <= self.r32(0x40022014) < SLOTS[0]
        super()._erase()


def crash_with_worn_journal_reaches_usb():
    """Worn journal pages and an image that crashes: the unit must still be recoverable over USB."""
    m = Worn(installed(CTX.variant("crash")))
    m.start()
    NEED(m.advance(40) == "loader", "restarted", len(m.launches), "times, the crash count is never kept, ready word",
         hex(m.r32(STATE)))


def lost_journal_keeps_the_confirmed_image():
    """Both journal pages bad: must not run the image that failed before without a trial."""
    bad = CTX.variant("sick")
    flash = installed(CTX.old)
    put(flash, SLOTS[0], bad.slot_bytes(0))
    put(flash, SLOTS[1], CTX.new.slot_bytes(1))
    put(flash, JOURNAL, b"\0" * 2 * PAGE)
    choice, _, _ = s.decide(flash)
    NEED(choice == (1, False), "chose the rejected image in slot A, not as a trial:", choice)


def package_copied_again_is_installed():
    """A card pulled during the copy has a short package. Copying it again must work."""
    m, _ = s.ready(CTX.old)
    good = CTX.new.package()
    with tempfile.TemporaryDirectory() as card:
        write_card(card, CTX.new, package=good[:20000], manifest=pack.manifest(good))
        first = Sender(m, CTX.library).run(card)
        write_card(card, CTX.new)
        second = Sender(m, CTX.library).run(card)
        NEED(second == "INSTALLED", "short copy:", first, "- complete copy:", second, result(card))


def card_moved_to_a_second_gimbal_installs():
    with tempfile.TemporaryDirectory() as card:
        write_card(card, CTX.new)
        outcomes = []
        for _ in range(2):
            m, _ = s.ready(CTX.old)
            outcomes.append(Sender(m, CTX.library).run(card))
        NEED(outcomes == ["INSTALLED"] * 2, outcomes, "second gimbal still runs", m.where)


def two_senders():
    """A second sender with another package must not mix images."""
    m, camera = s.ready(CTX.old)
    a, b = CTX.new, CTX.newer
    camera.ask(BEGIN, a.headers[1])
    for block in camera.blocks(a.headers[1], a.images[1])[:20]:
        camera.ask(DATA, block)
    camera.ask(BEGIN, b.headers[1])
    for block in camera.blocks(a.headers[1], a.images[1])[20:22]:
        NEED(camera.ask(DATA, block)["code"] == "NO_SESSION")
    NEED(camera.send(b.headers[1], b.images[1])["code"] == "OK")
    camera.ask(ACTIVATE)
    NEED(camera.trial()["build"] == b.id)
    m.sanity()


CASES = {k: v for k, v in list(globals().items()) if callable(v) and getattr(v, "__module__", "") == __name__
         and k not in ("image", "Worn", "begin_broken", "late_hang", "eager_broken", "misread_once")}


def main(names):
    bad = 0
    for name in names or CASES:
        start = time.time()
        try:
            CASES[name]()
            text = "holds"
        except AssertionError as failure:
            text, bad = f"FAILS: {failure}"[:420], bad + 1
        except Exception:
            text, bad = "ERROR " + traceback.format_exc()[-700:], bad + 1
        print(f"{name} ({time.time() - start:.0f} s): {text}", flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
