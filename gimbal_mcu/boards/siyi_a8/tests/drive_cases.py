"""What a debugger's fixed demand may do. suite.py runs these cases."""
import struct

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


CASES = {"fixed-limits": fixed_limits}
