# First motor test

One motor at a time, weak and brief, started over USB. It needs its own image, `motor-test`. No part of it has
run on a gimbal. The camera stays limp except during a test, which ends by itself within 2.4 seconds.

Supply 12 V, current limit as for stock. Hold the base. Leave the joint free and near the middle of its travel:
roll within 9 degrees of centre. Wait 10 seconds after power-up.

```sh
python3 tools/a8_motor_test.py wake --out wake-PRIVATE.json
python3 tools/a8_motor_test.py nudge yaw --volts 0.3 --out yaw-03-PRIVATE.json
```

1. `wake`: nine equal phases, then PA9 high for 1.5 s. Expect `COMPLETE`, no motion, and small current changes.
   A joint may feel stiffer. If it does not, PA9 may have the other polarity.
2. `nudge`: the field turns 1/8 electrical turn out and back, 11.25 degrees at the joint. Expect the count to rise
   and come back. If nothing moves, raise `--volts` in steps of 0.2, up to 1.0. Then roll and pitch.

`--volts` is the amplitude of one phase against the star point. Between two phases it is up to 1.73 times that.
The firmware scales it with the measured supply.

**Ctrl-C** stops a test. **Cut the power** if anything gets warm, smells, buzzes after a test has ended, moves by
itself, or if the supply reaches its current limit. After `STOPPED`, read the reason before the next try.

The gimbal stops by itself after 0.3 s without USB, at 300 mA (on stock's unconfirmed scale) from rest on any
current input, when another axis moves 3 degrees, when the motor leaves the expected range by 5.6 degrees, 3 degrees
before a travel limit, on a supply outside 10 to 13 V or a 1 V dip, and on any sensor fault.
