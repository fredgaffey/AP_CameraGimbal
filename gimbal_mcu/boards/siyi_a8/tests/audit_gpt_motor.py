"""Offline witnesses for motor safety failures. The six fault cases assert the unsafe outcome.
The guards case independently checks expected stops.

From the root build each needed variant once with nice -n 10 make -s -j1 -f
gimbal_mcu/boards/siyi_a8/build.mk OUT=build/siyi_a8/audit-bench
DEFINES="-DSIYI_A8_MOTOR_UNLOCK=1 -DSIYI_A8_USB_LOADER_ENTRY=0".
For audit-flight change the output suffix and add -DSIYI_A8_FLIGHT_RULES=1.
Run this file with the suite interpreter, -B and one case name. No device I/O.
"""
import math
import struct
import sys

from unicorn import UC_HOOK_MEM_WRITE

import suite
import whole_path as path
from machine import COMPARES, RETAINED

path.S = suite
need = suite.need


def run(m, seconds):
    need(m.run(seconds) is None and not m.violations, (m.reset_cause, m.violations[:2]))


def boot(flight=False, records=None):
    m = suite.machine("audit-flight" if flight else "audit-bench", records=records)
    need(m.boot(power_loss=True) == "application", "boot")
    m.run(1.5, until=lambda x: x.next_tick is not None)
    need(m.next_tick and m.motors() == "released", "startup")
    return m


class Link:
    # Reuse UART framing only. The encoders stay at a specified pose.
    read = path.Flight.read
    status = path.Flight.status
    answer = path.Flight.answer
    private = path.Flight.private
    siyi = path.Flight.siyi

    def __init__(self, m):
        self.m, self.seen, self.sequence, self.replies = m, {3: 0, 5: 0}, 0, []

    def arm(self):
        need(path.state(self.m) == path.READY and self.m.get("ready_ms") == 300, "not ready")
        self.siyi(0x0E, struct.pack("<hh", 0, 0))
        run(self.m, .015)
        need(path.state(self.m) == path.ACTIVE, (path.state(self.m), path.faults(self.m)))


def compares(m, axis=0):
    return tuple(m.r32(a) & 65535 for a in COMPARES[3*axis:3*axis+3])


def request_fixed(m, volts=4.0):
    m.put("motor_bench_permits", 15)
    m.put("motor_bench_deadline", m.get("ticks") + 4000)
    m.put("motor_bench_demand_v", volts)
    m.put("motor_bench_request", 1)


def fixed():
    m = boot(records=b"\xff" * 8192)
    m.imu_noise = False
    run(m, .08)
    need(path.state(m) == path.FAULT and path.faults(m) and (m.get("calibrated_axes") & 7) == 0, "no fault")
    request_fixed(m)
    run(m, .025)
    need(m.motors() == "driven" and path.state(m) == path.FAULT and m.uc.mem_read(m.names["latest"] + 12, 1)[0] == 0 and max(compares(m))-min(compares(m)) > 800, "inhibited")
    print("FAULT", hex(path.faults(m)), "fixed yaw", compares(m))
    m.put("motor_bench_demand_v", math.nan)
    run(m, .002)
    need(compares(m) == (600,)*3 and path.trips(m) & 64, "NaN not stopped")


def jump():
    m = boot()
    m.encoders[0] = 1100
    run(m, .32)
    m.put("motor_bench_permits", 15)
    m.put("motor_bench_request", 2)
    run(m, .45)
    need(path.state(m) == path.ACTIVE and m.motors() == "driven", "no baseline drive")
    baseline = compares(m)
    need(max(baseline)-min(baseline) > 300, baseline)
    samples = []

    def disturb(x):
        samples.append((x.encoders[0], compares(x)))
        x.encoders[0] = 1100 if len(samples) % 8 == 0 else 1100 ^ 512

    m.sense = disturb
    run(m, .04)
    flipped = tuple(1199-v for v in baseline)
    wrong = [c for raw, c in samples if raw != 1100]
    need(len(wrong) >= 135 and all(c == flipped for c in wrong), samples[:10])
    need(all(c == baseline for raw, c in samples if raw == 1100), "changed demand")
    need(path.state(m) == path.ACTIVE and not path.faults(m) and not path.trips(m), "stopped")
    print("yaw", baseline, "reversed", flipped, len(wrong), "of", len(samples))


def stuck():
    m = boot(True)
    m.encoders[1] = 0
    link = Link(m)
    link.answer(.34)
    m.put("motor_bench_permits", 15)
    link.arm()
    run(m, .55)
    q = struct.unpack("<3f", m.uc.mem_read(m.names["latest"], 12))
    need(path.state(m) == path.ACTIVE and not path.trips(m) and abs(q[1]) > 1.95, q)
    need(max(compares(m, 1))-min(compares(m, 1)) > 400, "off")
    print("roll from stuck zero", 1200*360/4096, "deg, q", q, "CCR", compares(m, 1))


def disarm():
    m = boot()
    link = Link(m)
    link.answer()
    writes = []
    latch = RETAINED + 80
    m.uc.hook_add(UC_HOOK_MEM_WRITE, lambda u, k, a, s, v, d: writes.append(v), begin=latch, end=latch)
    # Request precedes processing of the disarm in the same main-loop pass.
    def inject(x):
        if not x.get("motor_bench_request"):
            request_fixed(x)
            link.private(path.DISARM, struct.pack("<II", 9, link.boot_id))

    m.at("integration_poll", inject)
    run(m, .01)
    need(writes == [0xC5D2094B, 0x3A7C51E6], writes)
    need(m.motors() == "driven" and path.trips(m) == 0, "stopped")
    replies = [p for port, cmd, p in link.read() if port == path.CAMERA and cmd == path.DISARM]
    need(struct.pack("<IIB", 9, link.boot_id, 0) in replies, replies)
    print("retained", [hex(w) for w in writes], "yaw", compares(m))


def heat():
    # ARM EABI offsets of controller_.axis_[YAW].monitor.{held_us_,sustained_us_}.
    # Observe only. Wait through an actual five-second lease.
    m = boot(True)
    m.encoders[0] = 1100
    link = Link(m)
    link.answer(.34)
    m.put("motor_bench_permits", 15)
    link.arm()
    address = m.names["pointing_memory"] + 1240

    def timers():
        return struct.unpack("<QQ", m.uc.mem_read(address, 16))

    run(m, 4.95)
    before = timers()
    need(min(before) > 4000000 and m.motors() == "driven", (before, path.state(m)))
    run(m, .05)
    need(m.motors() == "off" and path.state(m) == path.READY, "lease did not expire")
    run(m, .30)
    need(min(timers()) >= min(before), timers())
    link.arm()
    need(timers() == (0, 0), timers())
    run(m, .55)
    need(m.motors() == "driven" and 0 < min(timers()) < 500000, timers())
    print("held and sustained us", before, "after re-arm", timers(), "yaw", compares(m))


def acceleration():
    m = boot(True)
    link = Link(m)
    link.answer(.24)
    name = "pitch_accel_max"
    reply = path.write_parameter(link, name, 10.0)
    need(reply == (0, 10.0) and path.read_parameter(link, name) == 10.0, reply)
    run(m, .35)
    m.put("motor_bench_permits", 15)
    link.arm()
    run(m, 1.0)
    # ARM GCC layout of Pointing::stabiliser_.target_pitch_, in radians.
    def target():
        return math.degrees(struct.unpack("<f", m.uc.mem_read(m.names["pointing_memory"] + 3828, 4))[0])

    start = target()
    need(abs(start) < .01, start)
    link.siyi(0x0E, struct.pack("<hh", 0, -200))
    run(m, .10)
    delta = abs(target() - start)
    need(.30 < delta < .42 and path.state(m) == path.ACTIVE, (delta, path.state(m)))
    need(max(compares(m, 2))-min(compares(m, 2)) > 10, compares(m, 2))
    print("10 deg/s^2 setting, pitch target moved by", delta, "deg in 100 ms", compares(m, 2))


def guards():
    # Require real drive before every injection and all nine neutral writes after it.
    for event, cause in (("stack", 0x1004), ("control", 0x1001), ("spi", None), ("adc", None)):
        m = boot()
        run(m, .01)
        request_fixed(m)
        run(m, .002)
        need(m.motors() == "driven" and max(compares(m)) - min(compares(m)) > 800, event)
        m.compare_log.clear()
        if event == "stack":
            m.w32(m.names["_stack_limit"], 0)
        elif event == "control":
            m.at("control_irq", suite.hang)
        elif event == "spi":
            m.spi_hang = True
        else:
            m.adc_hang = True
        if cause:
            need(m.run(.01) == "software" and m.r32(RETAINED + 28) == cause, event)
        else:
            run(m, .003 if event == "spi" else .210)
            need(path.trips(m) == (1024 if event == "spi" else 16), path.trips(m))
        need(m.motors() == "off" and [(a, v, width) for _, a, v, width in m.compare_log[-9:]]
             == [(a, 600, 2) for a in COMPARES], event)
        print(event, "stopped")


if __name__ == "__main__":
    cases = {f.__name__: f for f in (jump, fixed, stuck, disarm, heat, acceleration, guards)}
    cases[sys.argv[1]]()
