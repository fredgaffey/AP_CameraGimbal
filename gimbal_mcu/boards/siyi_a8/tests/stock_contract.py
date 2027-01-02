"""Our images under the motor contract that was written from stock's own code: PWM, pins, voltage, angle, load, and what a
stop, a fault or a hang does at every instruction of a motor update. Broken builds must be noticed.

  stock_contract.py [--quick] [--jobs N]     A8_MOTOR_CONTRACT is its folder in the evidence repository

Exits 2 if the contract is not there, 1 if a rule is broken. What is added here are the two limits that need the
real time: 0.25 s of peak voltage and 10 s of too much current.
"""
import os
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve()
CONTRACT = Path(os.environ.get("A8_MOTOR_CONTRACT", Path.home() / "gimble-re-control/firmware/evidence/motor-hardware"))
if not (CONTRACT / "test_ours.py").is_file():
    print(f"stock_contract.py: BLOCKED, nothing was run. No contract in {CONTRACT}")
    sys.exit(2)
os.environ["A8_REPO"] = str(HERE.parents[4])
sys.path.insert(0, str(CONTRACT))
import test_ours as shared  # noqa: E402

MOTOR = "boards/siyi_a8/motor.cpp"


def request(m, on=True, ticks=0):
    """The contract asks with a debugger's fixed demand, which may not exceed 2 V here. So the full range comes in where
    the controller's demand does."""
    if on:
        m.put("motor_bench_request", 0)
        shared.step(m, 0.01)
        m.contract.start_requested()
        suite.drive(m, *getattr(m, "volts", (0.0, 0.0, 0.0)))
    else:
        m.put("motor_bench_request", 0)
        m.contract.stop_requested()
    return shared.step(m, 0.01)


def demand(m, *volts):
    m.volts = volts


class Glide(list):
    """Encoder counts that travel to where they are put. Jumps are the business of encoder-jumps."""
    def __setitem__(self, at, value):
        if isinstance(at, slice):
            self.goal = list(value)
        else:
            super().__setitem__(at, value)
            self.goal = list(self)

    def step(self, _):
        for i, goal in enumerate(getattr(self, "goal", self)):
            away = (goal - self[i] + 2048) % 4096 - 2048
            list.__setitem__(self, i, (self[i] + max(-7, min(7, away))) % 4096)


def active(name, volts=(2.0, -1.5, 1.0), seed=1):
    m = plain_active(name, volts, seed)
    m.encoders = Glide(m.encoders)
    m.sense = m.encoders.step
    return m


import ours  # noqa: E402
import suite  # noqa: E402

plain_active = ours.active
ours.request = shared.request = request
ours.demand = shared.demand = demand
shared.active = active


def peak(name):
    m = shared.active(name, (10, 0, 0))
    shared.step(m, 0.6)
    return m.contract.rules()


def current(name):
    m = shared.active(name, (3.0, -3.0, 3.0))
    m.adc[1, 7] = 3000
    shared.step(m, 16)  # the guard's healthy mark pauses the motors after about 5 s, and the contract counts from there
    assert m.reset_cause is None and m.contract.driven(), "the motors must go on"
    return m.contract.rules()


LIMITS = {"PEAK": (peak, [(MOTOR, "peak_ticks >= Stock::PEAK_TICKS + 20", "peak_ticks >= 1200")]),
          "CURRENT": (current, [(MOTOR, "raw >= Stock::CURRENT_CODE", "raw >= 4096")])}


def limit(rule, broken):
    def run():
        try:
            found = LIMITS[rule][0](f"no-{rule.lower()}" if broken else "unlocked")
        except BaseException:
            return traceback.format_exc(limit=-2)
        return "" if set(found) == ({rule} if broken else set()) else f"found {found}"
    return run


def main():
    shared.KNOWN = set()
    shared.MUTANTS["ANGLE"] = [(MOTOR, "Gimbal::commutate(count[i], ", "Gimbal::commutate((count[i] + 100) & 4095, ")]
    shared.MUTANTS.pop("CURRENT", None)  # its text is stock_contract's own now
    bad = shared.main()
    for rule, (_, edits) in LIMITS.items():
        shared.build(f"no-{rule.lower()}", edits)
    tasks = [(rule, broken) for rule in LIMITS for broken in (False, True)]
    for (rule, broken), text in zip(tasks, shared.forked([limit(*t) for t in tasks], 3)):
        bad |= bool(text)
        print(f"{'FAIL  ' if text else 'ok    '}{rule} {'without the limit is noticed' if broken else 'kept'} {text}", flush=True)
    return int(bad)


if __name__ == "__main__":
    sys.exit(main())
