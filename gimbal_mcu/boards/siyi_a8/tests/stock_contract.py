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


def peak(name):
    m = shared.active(name, (10, 0, 0))
    shared.step(m, 0.6)
    return m.contract.rules()


def current(name):
    m = shared.active(name, (3.0, -3.0, 3.0))
    m.put("motor_bench_deadline", m.get("ticks") + 80000)
    m.adc[1, 7] = 3000
    shared.step(m, 10.3)
    assert m.reset_cause is None and m.contract.driven(), "the motors must go on"
    return m.contract.rules()


LIMITS = {"PEAK": (peak, [(MOTOR, "peak_ticks >= Stock::PEAK_TICKS", "peak_ticks >= 1100")]),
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
