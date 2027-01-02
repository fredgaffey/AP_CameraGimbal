"""What a debugger's fixed demand may do, and what wrong encoder counts may do. suite.py runs these cases."""
import math

from trials import forked

S = None  # the running suite, set by it
FIXED = 1
DEMAND, EXPIRED, CONTROLLER = 64, 128, 2048  # trip reasons
FAULT = 4


def need(condition, message):
    S.need(condition, message)


def state(m):
    return m.uc.mem_read(m.names["output"] + S.OUTPUT_STATE, 1)[0]


def ready(records=None, **options):
    m = S.machine("unlocked", records=records, **options)
    need(m.boot(power_loss=True) == "application" and m.run(1.3) is None, "no start")
    m.put("motor_bench_permits", 15)
    return m


def ask(m, volts, axis=0, seconds=60):
    """A new request, whatever came before."""
    m.put("motor_bench_request", 0)
    need(m.run(0.002) is None, "reset")
    for i in range(3):
        m.put("motor_bench_demand_v", volts if i == axis else 0.0, i)
    m.put("motor_bench_after", m.get("motor_bench_stops"))
    m.put("motor_bench_deadline", m.get("ticks") + round(seconds * 4000))
    m.put("motor_bench_request", FIXED)
    need(m.run(0.005) is None, "reset")


def refused(m, volts, reason, axis=0):
    ask(m, volts, axis)
    got = m.get("motor_trip_reasons")
    need(m.motors() != "driven" and got & reason, f"{volts} V: {m.motors()}, trips {got:#x}, state {state(m)}")


def granted(m, volts, axis=0):
    ask(m, volts, axis)
    need(m.motors() == "driven", f"{volts} V: {m.motors()}, trips {m.get('motor_trip_reasons'):#x}, state {state(m)}")


def fixed_limits():
    """1 V without calibration and 2 V with it, for 10 s, and nothing while a sensor, the timing or the program is in
    fault. The same for a fault that comes while it drives."""
    def levels(m, most):
        for axis in range(3):
            for sign in (1, -1):
                granted(m, sign * most, axis)
                refused(m, sign * (most + 0.01), DEMAND, axis)
        for value in (float("nan"), float("inf")):
            refused(m, value, DEMAND)

    def no_calibration(m):
        levels(m, 1.0)

    def one_page_missing(m):
        levels(m, 1.0)

    def calibrated(m):
        levels(m, 2.0)

    def time_limit(m):
        granted(m, 1.0)
        began = m.time
        need(m.run(11, until=lambda x: x.get("motor_trip_reasons")) is None and m.motors() != "driven", "no time limit")
        took = (m.time - began) / 1e6
        need(9.9 < took < 10.1 and m.get("motor_trip_reasons") & EXPIRED, f"{took} s")
        refused_at = m.get("fixed_ticks")
        need(refused_at > 39000, "no count")
        m.put("motor_bench_request", 0)
        m.run(0.05)
        granted(m, 1.0)  # a little rest gives a little time
        m.run(0.2, until=lambda x: x.motors() != "driven")
        need(m.motors() != "driven", "a second request starts the time again")
        need(m.run(2) is None, "reset")
        granted(m, 1.0)

    def frozen(x):
        x.imu_raw, x.imu_noise = (0, 4096, 0, 0, 0, 0), False

    def rail(x):
        x.imu_raw = (*x.imu_raw[:4], 32767, x.imu_raw[5])

    def no_encoders(x):
        x.encoders = None

    def control_late(x):
        x.at("integration_tick", S.hang)

    def fault(change):
        """Before the request at every phase of the idle fault's clearing, and during the drive."""
        def run(m):
            good = m.imu_raw, m.imu_noise, m.encoders

            def sense(x):
                change(x)
            granted(m, 1.0)
            m.sense = sense
            need(m.run(0.3, until=lambda x: x.motors() != "driven") is None and m.motors() != "driven", "goes on in the fault")
            for _ in range(60):
                need(m.run(0.04) is None, "reset")
                ask(m, 1.0)
                need(m.motors() != "driven", f"driven in the fault, state {state(m)}")
            m.sense = None
            m.imu_raw, m.imu_noise, m.encoders = good
            m.put("motor_bench_request", 0)
            need(m.run(2.7) is None, "reset")
            granted(m, 1.0)
        return run

    def adc(m):
        granted(m, 1.0)
        m.adc_hang = True
        need(m.run(0.3) is None and m.motors() != "driven", "goes on without supply readings")
        refused(m, 1.0, 16)
    blank = b"\xff" * 8192
    S.each_forked(ready(blank), [("no calibration", no_calibration)])
    for page in (1, 2):  # joints, IMU
        records = bytearray(S.whole_path.records())
        records[2048 * page:2048 * (page + 1)] = b"\xff" * 2048
        S.each_forked(ready(bytes(records)), [(f"page {page} missing", one_page_missing)])
    return S.each_forked(ready(S.whole_path.records()), [
        ("levels", calibrated), ("time", time_limit), ("IMU frozen", fault(frozen)), ("gyro at its rail", fault(rail)),
        ("encoders gone", fault(no_encoders)), ("no supply readings", adc)])


def torque_angle(compares, count):
    """Degrees between the field that the phases make and the one for the true count, or None without voltage."""
    a, b, c = (600 - x for x in compares)
    alpha, beta = (2 * a - b - c) / 3, (b - c) / math.sqrt(3)
    if math.hypot(alpha, beta) < 20:
        return None
    rotor = (4095 - count) * 4 % 4096 * 2 * math.pi / 4096
    q = -alpha * math.sin(rotor) + beta * math.cos(rotor)
    d = alpha * math.cos(rotor) + beta * math.sin(rotor)
    return math.degrees(math.atan2(d, q))


PATTERNS = {"seven of eight": lambda i: i % 8 != 0, "every second": lambda i: i % 2 == 1, "one of eight": lambda i: i % 8 == 1,
            "stays": lambda i: True, "bursts of four": lambda i: i % 40 < 4}


def rare(i):
    return i % 40 == 1


def encoder_jumps():
    """A count that no joint can reach never turns the field, and too many of them stop the motor, also with good ones in
    between. Each bit, pattern and axis, with joints at rest and up to 45 rad/s, under a demand of the controller."""
    def trial(axis, bit, speed, wrong, stops_ms):
        def run(m):
            true = float(m.encoders[axis])
            worst, used, samples = [0.0], [], [0]
            volts = [0.5, 0.5, 0.5]
            volts[axis] = 2.0

            def sense(x):
                nonlocal true
                if used and x.motors() == "driven":  # what the last update made of the last sample
                    off = torque_angle([x.r32(a) & 0xFFFF for a in S.COMPARES[3 * axis:3 * axis + 3]], used[-1])
                    worst[0] = max(worst[0], abs(off or 0.0))
                samples[0] += 1
                true += speed * min(samples[0], 400) / 400
                real = int(true) % 4096
                used.append(real)
                i = samples[0] - 600
                x.encoders[axis] = real ^ (1 << bit) if i >= 0 and wrong(i) else real
            S.drive(m, *volts)
            need(m.run(0.05) is None and m.motors() == "driven", f"no drive: {m.motors()}")
            m.sense = sense
            need(m.run(0.149) is None and m.motors() == "driven",
                 f"stopped without a wrong count, trips {m.get('motor_trip_reasons'):#x}")
            began = m.time
            m.run(0.1, until=lambda x: x.motors() != "driven")
            took = (m.time - began) / 1000
            need(worst[0] < 12, f"the field was {worst[0]:.0f} degrees off")
            if stops_ms is None:
                need(m.motors() == "driven", f"stopped after {took:.1f} ms, trips {m.get('motor_trip_reasons'):#x}")
            else:
                need(m.motors() == "off" and took < stops_ms, f"{m.motors()} after {took:.1f} ms")
                need(m.get("motor_trip_reasons") & 8, f"trips {m.get('motor_trip_reasons'):#x}")
                m.run(0.1, until=lambda x: need(x.motors() != "driven", "driven again"))
        return run
    trials = []
    for bit in (5, 8, 9, 10):  # test_drivers.cpp tries all of them with every speed
        for k, (name, wrong) in enumerate(PATTERNS.items()):
            speed = (0, 1.7, -7.3)[(bit + k) % 3]
            trials.append((f"bit {bit}, {name}, {speed} counts", trial(k % 3, bit, speed, wrong, 40)))
    for axis, speed in enumerate((0, 7.3, -7.3)):
        trials.append((f"rare, {speed} counts", trial(axis, 9, speed, rare, None)))
    found = forked(ready(S.whole_path.records()), trials)
    bad = {k: v for k, v in found.items() if v}
    need(not bad, f"{len(bad)} of {len(found)}: {bad}")
    return f"{len(found)} patterns"


CASES = {"fixed-limits": fixed_limits, "encoder-jumps": encoder_jumps}
