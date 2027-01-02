"""The log on the whole image in the emulator: it changes no motor output, it explains a fault, and
it survives a reset. Run through suite.py, which also runs the mutants that these cases must catch."""
import hashlib
import json
import math
import shutil
import struct
import tempfile
from pathlib import Path

from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1

import whole_path as W
from whole_path import CAMERA, EXTERNAL, HEALTH, Flight, board, need, start

LOG = 0x65
EVENT, FAST, LOOP, SLOW = range(4)
BURST, PREVIOUS = 1, 2
START, CRASH, STATE, FAULT, FAULT_AXIS, COMMAND = 1, 2, 3, 4, 5, 7


def ask(flight, fast_hz=100, loop_hz=25, flags=0, next_event=0):
    flight.private(LOG, struct.pack("<4B2H", 1, flags, fast_hz, loop_hz, next_event, 0))


def decode(frames):
    """(header, raw records) of each log frame"""
    out = []
    for port, command, p in frames:
        if port == CAMERA and command == LOG:
            layout, kind, count, flags, sequence, step, time, sent = struct.unpack_from("<4B2H2I", p)
            size = (len(p) - 16) // max(count, 1)
            need(layout == 1 and count and size == (32, 32, 72, 72)[kind], f"log frame {p[:16].hex()} of {len(p)}")
            out.append((dict(kind=kind, flags=flags, sequence=sequence, step=step, time=time, sent=sent),
                        [p[16 + size * i:16 + size * (i + 1)] for i in range(count)]))
    return out


def events(log):
    names = "time sequence check code detail axis start bits v0 v1 v2 v3".split()
    return [dict(zip(names, struct.unpack("<I2H4BI4f", r))) for h, records in log if h["kind"] == EVENT for r in records]


def no_effect():
    """Motor output is the same to the bit without a log, with it, flooded and with a stuck link.
    The emulator lets an interrupt in only between blocks of code, so a busier main loop moves the
    start of control and of the sensor reads by some microseconds. Here both get the time of their
    tick, so that only what the log itself does to control could make a difference."""
    def tick_time(x):
        now = x.uc.reg_read(UC_ARM_REG_R0) | x.uc.reg_read(UC_ARM_REG_R1) << 32
        now = now // 250 * 250 + 100
        x.uc.reg_write(UC_ARM_REG_R0, now & 0xFFFFFFFF)
        x.uc.reg_write(UC_ARM_REG_R1, now >> 32)

    def run(x, each):
        flight = x.flight
        x.at("integration_tick", tick_time)
        x.compare_log = []
        for i in range(25):
            flight.siyi(0x0E, struct.pack("<2h", 150 - 8 * i, -200))
            each(x, i)
            need(x.run(0.02) is None and x.motors() == "driven", f"{x.motors()}, {x.reset_cause}")
        log = decode(flight.read())
        return tuple(x.compare_log), len(log), {h["kind"] for h, _ in log}

    def normal(x, i):
        if i == 0:
            ask(x.flight)

    def flood(x, i):
        ask(x.flight, 255, 255)
        for _ in range(3):  # each request for the oldest events sends them all again
            ask(x.flight, 255, 255)

    def stuck(x, i):
        if i == 0:
            ask(x.flight, 255, 255)
            x.transmit_hang.add(CAMERA)
    m = board()
    m.flight = start(m)
    zero = (m.time - m.flight.began) / 1e6

    def base(t):
        t = math.floor((m.flight.began + t * 1e6) / 250) * 250e-6 - zero  # of the tick, for the same reason
        return 4 * math.sin(6 * t), 5 * math.sin(5 * t), 0
    m.flight.base = base
    need(m.run(0.3) is None, "reset")
    folder = Path(tempfile.mkdtemp(prefix="a8-log-"))
    cases = [("without", lambda x, i: None), ("normal", normal), ("flooded", flood), ("stuck", stuck)]

    def saved(name, each):
        def go(x):  # in a process of its own, so that all start from the same moment
            compares, frames, kinds = run(x, each)
            digest = hashlib.sha256(repr(compares).encode()).hexdigest()
            (folder / name).write_text(json.dumps([digest, len(compares), frames, len(kinds)]))
        return go
    try:
        W.S.each_forked(m, [(name, saved(name, each)) for name, each in cases])
        results = {name: json.loads((folder / name).read_text()) for name, _ in cases}
    finally:
        shutil.rmtree(folder)
    first = results["without"]
    need(first[1] > 15000 and first[2] == 0, f"{first}")
    need(all(r[:2] == first[:2] for r in results.values()), f"motor output differs: {results}")
    need(results["normal"][2] > 20 and results["normal"][3] == 4, f"kinds missing: {results}")
    need(results["flooded"][2] >= results["normal"][2], f"{results}")
    return f"{first[1]} compares equal, frames {[r[2] for r in results.values()]}"


def fault_and_reset():
    """A fault leaves its values and a burst from before it. A hang leaves the last moments for the next start."""
    m = board()
    flight = start(m)
    ask(flight)
    need(m.run(0.6) is None, "reset")
    log = decode(flight.read())
    seen = events(log)
    need([e["code"] for e in seen][:1] == [START] and any(e["code"] == STATE and e["detail"] == 3 for e in seen),
         f"events {seen}")
    need([e["sequence"] for e in seen] == list(range(len(seen))), "events missing or double")
    m.spi_hang = True
    need(m.run(0.02) is None, "reset")
    fault_time = m.time
    need(m.run(0.02, until=lambda x: x.reset_cause) is None, "reset")
    m.spi_hang = False
    need(m.run(0.1) is None, f"reset {m.reset_cause}")
    ask(flight, flags=2, next_event=len(seen))
    for _ in range(3):
        need(m.run(1.0) is None, f"reset {m.reset_cause}")
        ask(flight, flags=2, next_event=len(seen))
    log = decode(flight.read())
    later = events(log)
    faults = [e for e in later if e["code"] == FAULT]
    need(faults and faults[0]["bits"] and faults[0]["v0"] > 1, f"fault not explained: {later}")
    need({e["axis"] for e in later if e["code"] == FAULT_AXIS} == {0, 1, 2}, "axis values missing")
    burst = [h["sequence"] + i for h, records in log if h["flags"] & BURST for i in range(len(records))]
    times = [h["time"] for h, _ in log if h["flags"] & BURST]
    need(len(burst) > 240 and burst == sorted(set(burst)), f"burst of {len(burst)}")
    need(times[0] < faults[0]["time"] - 80000 and times[-1] > faults[0]["time"], "burst does not span the fault")

    # Control hangs: the tick resets the board
    before = m.get("control_ticks")
    m.at("integration_tick", W.S.hang)
    need(m.run(0.2) == "software" and before, "no reset")
    last = flight.sequence
    m.hooks_at.clear()
    m.boot()
    flight.seen = {EXTERNAL: 0, CAMERA: 0}
    flight.until(lambda: m.next_tick is not None, 1.5, "start")
    need(m.run(0.3) is None, "reset")
    ask(flight)
    need(m.run(1.0) is None, "reset")
    ask(flight)
    need(m.run(1.5) is None, "reset")
    log = decode(flight.read())
    old = [r for h, records in log if h["flags"] & PREVIOUS for r in records]
    need(len(old) > 200, f"{len(old)} samples from before the reset")
    need(any(e["code"] == CRASH and e["detail"] == 0 and e["bits"] == 0x1001 for e in events(log)), "crash not named")
    need(any(e["code"] == FAULT and e["start"] == 0 for e in events(log)), "events of the last run are gone")
    return f"{len(burst)} samples around the fault, {len(old)} from before the reset"


def crc(data, extra):
    value = 0xFFFF
    for byte in [*data, extra]:
        x = (byte ^ value) & 0xFF
        x ^= x << 4 & 0xFF
        value = value >> 8 ^ x << 8 ^ x << 3 ^ x >> 4
    return struct.pack("<H", value & 0xFFFF)


def heartbeat(sequence):
    frame = struct.pack("<7B", 9, 0, 0, sequence, 1, 1, 0) + b"\0\0" + struct.pack("<I5B", 0, 2, 3, 0, 4, 3)
    return b"\xfd" + frame + crc(frame, 50)


def texts(data):
    """(severity, text) of every STATUSTEXT with a good checksum"""
    found, at = [], 0
    while (at := data.find(b"\xfd", at)) >= 0:
        size = data[at + 1] if at + 12 <= len(data) else 0
        frame = data[at + 1:at + 10 + size]
        if data[at + 7:at + 10] == b"\xfd\0\0" and crc(frame, 83) == data[at + 10 + size:at + 12 + size]:
            found.append((frame[9], frame[10:].rstrip(b"\0").decode()))
        at += 1
    return found


def own_words():
    """Without a camera that speaks, the gimbal tells the autopilot itself, once."""
    m = board()
    flight = Flight(m)
    flight.until(lambda: m.next_tick is not None, 1.5, "start")
    for i in range(10):
        m.receive(EXTERNAL, heartbeat(i))
        need(m.run(0.5) is None, "reset")
    boot = flight.status()["boot_id"]
    for i in range(3):
        flight.private(0x63, struct.pack("<2I", 1 + i, boot))
        need(m.run(0.3) is None, "reset")
    said = texts(m.transmitted[EXTERNAL])
    need(said.count((4, "Gimbal: motors off until power is switched off")) == 1, f"{said}")
    ask(flight, flags=1)
    return f"{said}"


CASES = {"log-no-effect": no_effect, "log-fault-and-reset": fault_and_reset, "log-own-words": own_words}
