# A8 Mini hardware model: heat, sensors and bench limits

**No motor, driver or material of this unit has been measured.** Motor resistance, arm material and the joints
inside the motors are guesses with wide bounds, taken from similar parts. A "chance" below is the share of
samples drawn from those bounds. It is not a failure rate. Nothing here has run on hardware.

```sh
python3 hardware.py --masses        # mass, size, inertia
python3 hardware.py --cpp           # the same values as Sim::Plant_Config for sim/gimbal_plant.h
python3 network.py                  # the lumped model, best values
python3 heat3d.py                   # lumped model against the heat equation in 3D
python3 sample.py stall --where bench --axis pitch   # ranges. All runs: see "Redo the results"
python3 measure.py my-readings.toml --write          # put bench readings into hardware.toml
python3 identify.py --units 20      # motor values from the supply's current, on simulated units
python3 test_hardware.py            # all tests, each also on a broken version
```

`hardware.toml` is the only place for numbers about this hardware. Each has a unit, bounds, a source and a kind:
measured, published, derived or guessed. General code asks for a board by name:
`hardware.load("siyi_a8")["motor.r_pitch_ohm"]`. Another board gets its own `boards/<name>/hardware/hardware.toml`.

## Answers

Voltages are phase peak on the 9 V scale, as in the firmware. One motor is held still, which is the worst case.
A reversed motor runs into its stop at full drive, so it counts as a stalled motor at up to 5 V.

**Winding temperature, and the chance that some motor part passes its limit.** Bench: 18 to 30 degC, still air,
unit warm. Worst motor of the three, which is yaw, because it sits under the hot base. Ranges are 5 to 95 %.

| Drive | Heat in the motor | Winding at 174 s | 10 s | 87 s (half of stock) | 174 s (stock) | 1 hour |
| --- | --- | --- | --- | --- | --- | --- |
| 0.5 V | 0.02 to 0.08 W | 29 to 47 degC | 0 % | 0 % | 0 % | 0 % |
| 1.9 V | 0.3 to 1.1 W | 39 to 68 degC | 0 % | 0 % | 0 % | 0 % |
| 2 V | 0.3 to 1.3 W | 40 to 70 degC | 0 % | 0 % | 0 % | 0 % |
| 3 V | 0.7 to 2.9 W | | 0 % | 0 % | 0.4 % | 5 % |
| 4 V | 1.2 to 5 W | | 0 % | 4 % | 12 % | 26 % |
| 4.5 V | 1.6 to 6.4 W | 71 to 167 degC | 0.2 % | 10 % | 24 % | 44 % |
| 5 V | 2 to 7.9 W | 79 to 189 degC | 0.3 % | 20 % | 40 % | 59 % |

* **Hottest part:** the winding. First over its limit: the winding in about 60 % of cases, otherwise glue or plastic
  next to the motor. The driver chip never came first.
* **Time to the first limit** at 5 V on the bench: later than 14 s in 99 % of cases, 35 s in 95 %, 280 s in half.
  In the sun at 45 degC, without wind: 6, 12 and 62 s. Roll and pitch last about 1.5 times longer on the bench.
* **Hot start:** at 45 degC in the sun, 2 V for 174 s passes a limit in 2 % of cases, 5 V for 10 s in 4 %, and 5 V for
  87 s in 62 %. The electronics are then the problem before any motor turns: the MCU passes 105 degC in 12 % of cases
  and the image processor its guessed limit in 30 %. Do not test there.
* **Normal flight and a hard imbalance** (1.2 to 1.9 V for ever, just under the rule): no motor part over its limit in
  flight or on the bench. In the sun at 45 degC without wind, 0.5 %.

**Are stock's limits plausible?** Up to 2 V yes: on a bench no time limit is needed there, and 1.9 V is a sensible threshold.
The 174 s alone would not protect a motor at 3.5 V or more. Stock covers that with a second rule, more than 4.5 V for 0.25 s
in mode 0 and more than 4.3 V for 0.125 s in mode 3, which cuts the drive to about 2 V. In mode 0 a motor
held at 3.5 to 4.5 V has only the 174 s.

**Are our bench limits safe?** The settings in this tree are: 1 V for a held joint, and off after 10 s above 1.9 V. They hold in
all but 0.3 % of cases even at 5 V. Half of stock's times, 57 and 87 s, are safe up to 3 V, but at 5 V 20 % of
cases pass a limit. So **keep 10 s above 3 V.** If the 57 and 87 s rule is used, use it for 1.9 to 3 V only. Raising
this needs the motor's resistance first.

### Limit on the power supply

At 12 V. The electronics alone should take 0.33 to 0.50 A (the maker says 5 W on average, 12 W at most).

| Step | Should draw | Set the limit to | Stop if |
| --- | --- | --- | --- |
| Motors locked | 0.33 to 0.50 A | 0.7 A | above 0.6 A for more than a minute |
| One motor, up to 1 V | 0.01 to 0.03 A more | 0.7 A | 0.1 A more than locked |
| Three motors, up to 2 V | up to 0.36 A more | 0.9 A | 0.4 A more than locked |
| Full drive, 5 V, at most 10 s | one motor 0.18 to 0.75 A more | 1.2 A | the case is too hot to hold |

If the unit does not start at 0.7 A, its start-up peak is higher: use 1.0 A for locked motors. **The supply limit does not protect a winding.** With 0.7 A, about 3 W can still go into one motor,
the same as 4.5 V at 10 ohm. It protects against shorts and wrong wiring. The firmware's time limits protect the motor.

## Heat and the sensors

* The IMU warms by 6 to 18 K after switch-on, fastest at 2.5 to 11 K per minute. A stalled pitch motor at 2 V adds up to 2 K in
  174 s, at 5 V up to 11 K. Roll and yaw add less than 1 K.
* The gyro bias then moves by 0.06 to 0.27 deg/s, if the part is as good as its family. Stock has a correction table over temperature,
  which would take most of that away. This is not counted here.
* **Roll and pitch cope.** `fusion.cpp` runs the real estimator: 0.05 deg of tilt for a typical warm-up, 0.2 deg for a bad one.
  It was run without the motor loop, which adds its own lag.
* **Heading does not**, without the vehicle's heading: it turns with the bias, 4 to 16 deg per minute. Gravity cannot show
  this. Use the vehicle's heading, or measure the bias again after ten minutes of warming.

| Gyro and accelerometer into the estimator | Worst tilt after 10 s |
| --- | --- |
| Bias moves 0.1 deg/s in 2 minutes | 0.05 deg |
| Bias moves 0.5 deg/s in 2 minutes | 0.2 deg |
| Bias moves 1.1 deg/s in 2 minutes, the worst listing | 0.5 deg |
| 0.5 deg/s uncorrected at start | 2.2 deg, then settles |
| 3.4 deg/s uncorrected at start, just under the 3.5 limit | 9 deg, reports coasting |
| Accelerometer drifts by 15 mg | 0.9 deg, and nothing in the unit can see it |

| Sensor | How far to trust it | Fails by | Seen by | Default that follows |
| --- | --- | --- | --- | --- |
| Gyro | Best sensor for seconds. Bias 0.5 to 1 deg/s uncorrected, 0.005 to 0.06 deg/s per K | bias, rail at 500 deg/s, frozen value | gravity for roll and pitch, encoders, rail count | noise 0.08 deg/s (0.04 to 0.36). Keep the 3.5 deg/s bias limit, and load the factory calibration |
| Accelerometer | Best for minutes. Offset up to 50 mg = 3 deg uncorrected, 0.05 to 1 mg per K | vibration, turns of the vehicle, offset | size is not 1 g. An offset is not seen | noise 0.002 g (0.001 to 0.008). Do not fault below 50 mg, or 3 deg |
| Encoder | No drift over time. 0.7 deg straightness, 1.1 over temperature, 0.015 deg per K | stuck or wrong reply, weak magnet when hot | joint speed, gyro | noise 0.03 deg (0.015 to 0.2), step 0.088. Do not compare absolute angles closer than 2 deg |
| IMU temperature | Within about 3 K. It is not the motor's temperature | frozen value | no change in a second | Never use it to judge a motor |
| Motor temperature | **No sensor.** | | only by voltage and time | the time limits above. Later perhaps by resistance, see below |

The core's own checks (`core/sensor_guard.cpp`: 20 deg between gravity and joints, 10 and 15 deg for a stuck encoder, 3 deg for a joint
that does not answer) lie well above these errors, so they need no change.

Above 85 degC no claim holds for the IMU or the image sensor. The encoder family is rated to 125 degC. The IMU and encoder types are not read from their
markings, so these figures are for the families that their registers resemble.

## Motor values without touching the motor wires

`identify.py` holds the procedure: steps, stop rules and sums. It does not move anything itself. A machine with
`run(step)` does, and today that is only the simulation in `identify_sim.py`. **It has never run on hardware.**
No step uses more than 2 V, which is safe for an hour on a bench in every sample above. One motor takes about five minutes.

1. **Direction.** A vector that stands still moves 80 electrical degrees to each side. The rotor must follow, the same way and in the same place.
2. **Resistance.** The joint loop holds the joint. Volts along the rotor's field are added, which make heat and no torque:
   `input power = 1.5 V^2 / R / efficiency`. 24 readings at 1.5 and 2 V, both signs and four angles, each between two at 0 V, so that
   the drifting load of the camera drops out. The result includes the driver and wiring, as the motor model needs.
3. **The MCU's nine current inputs.** The same runs show which input follows which phase, and the supply gives the scale.
   Stock turns these readings into `(volts - 1.65) * 4000`, probably mA, which would be 310 counts per ampere.
   If that agrees with the supply, both are used.
4. **Torque constant.** Best: stick a known weight on the camera (0.74 mN m in the simulation, such as 5 g at 15 mm) and turn slowly
   both ways with and without it. Yaw does not feel a weight, unless the unit lies on its side. Or: the volts that remain beyond the current when the joint turns at 126 deg/s.
5. **Friction and cogging** from a slow turn both ways, **inertia** from short pushes.
6. **Winding temperature.** The same resistance reading before and after two minutes at 2 V.

Simulated units with everything drawn from the bounds, 80 per row. The error is from the truth. All have the 9 V rail measured with a
voltmeter at its test point, except one row.

| Resistance: supply and MCU readings | Typical error | 95 % below |
| --- | --- | --- |
| Display in steps of 10 mA, MCU inputs usable in some units | 2.2 % | 7 % |
| 1 mA, the same | 2.1 % | 6 % |
| 1 mA, rail not measured | 3.2 % | 11 % |
| 10 mA, MCU inputs useless | 3.2 % | 9 % |
| 1 mA, MCU inputs useless | 2.7 % | 10 % |
| Logger with 0.1 mA, 50 a second, MCU inputs useless | 2.5 % | 10 % |

| Other values, 1 mA display | Typical error | 95 % below | Stated error holds the truth (2 standard errors) |
| --- | --- | --- | --- |
| Counts per ampere of the MCU inputs | 2 % | 7 % | 98 % |
| Torque constant, by weight | 2.5 % | 10 % | 98 % |
| Torque constant, by turning (needs the MCU inputs) | 10 % | 34 % | 97 % |
| Friction in volts | 8 % | 20 % | 98 % |
| Cogging in volts | 7 % | 43 % | 100 %, errors stated too large |
| Inertia | 4.5 % | 32 %, or 12 % with the weight | 96 % |
| Warming of the winding (needs the MCU inputs) | 1 K | 4.5 K | 100 % |
| Inductance | not possible | | readings at 500 Hz, and the current settles in 0.2 ms |

| Fault, 60 units each (open phase 40) | Stopped before the other tests |
| --- | --- |
| Wrong phase order | all, three of them named as reversed |
| Reversed motor | all |
| Disconnected motor | all, also with a 10 mA display. 3 to 5 named as jammed |
| One open phase | all, but mostly named as reversed or a wrong encoder zero. A few get as far as the resistance step |
| None | 1 healthy unit of 80 was stopped as well: a weak motor with much friction |

**What limits it.** The converter's efficiency is not known, only guessed at 80 to 94 %. That alone is 3 % of resistance, and a better display does not help.
The rail enters squared. The simulation assumes that the camera's load flickers by 2 to 12 mA. That helps a coarse display, because it
moves the rounding. With a perfectly steady load, 10 mA steps would be worse than shown.

**Temperature instead of a timer?** Only if the MCU's inputs turn out to measure phase current. Then 4.5 K is good enough to protect a
motor that limits at 120 degC, and it could later replace the 10 s timer. The supply alone is too coarse: 3 % of resistance is 8 K in the best case, and
the camera's load changes as much. Until the inputs are understood, the timers stay.

### Which supply

| | |
| --- | --- |
| Must have | 12 V, 1.5 A, adjustable current limit, display steps of 10 mA or finer |
| Buy | steps of **1 mA**, readable by a computer over USB. Makers' examples: Korad KA3005P, Owon SPE series. Their low-current accuracy is from listings and forum posts, so check before buying. Only steps matter here, a constant error drops out |
| Not needed | 0.1 mA. A Nordic PPK2 does not fit: it gives at most 5 V |

One motor at 10 ohm and 2 V adds 0.05 A at 12 V, 0.02 A at 25 ohm, 0.17 A at 3 ohm.

### What the firmware and the runner lack

The runner, its safety rules and the link belong to `gimbal_mcu/rig` (branch `gimbal-mcu-tuning-rig`). It should import `identify.py`
and give it a machine. The steps, limits and sums stay here, and only here. From its `docs/tuning-rig.md` and `bench_stream.h` as of 2 January 2027:

| Missing | Why |
| --- | --- |
| The tuning requests 0x73 to 0x77 | No firmware answers them yet |
| Test signal **field**: volts along the rotor's field, either sign, with the joint loop running | Step 2, 3 and 6. Our commutation has only torque volts today |
| Test signal **still vector**: fixed electrical angle from the start position, rising in 0.2 s, loop of that motor off | Step 1 |
| Whole vector at most 2 V during a test, both parts together | The limit of today counts torque volts only |
| Field volts and vector angle in the stream | To know what was applied |
| All **nine** raw current readings, as means over each frame | The stream has three, "per motor", and the largest. Nobody knows which input belongs to which motor |
| Current inputs converted at a fixed point of the PWM cycle | They are now read one per pass of the main loop |
| A reader for the supply, with the time of each reading | Step 2 |
| The bench rule "1 V for a held joint, 5 s" must not count field volts | They do not push. The heat is covered by the 2 V limit |

## Measure these first

Share of today's range (winding at 174 s and 5 V) that is left after a reading, from `measure.py --rank`:

| Reading | How | Range left |
| --- | --- | --- |
| 1. Resistance of all three motors | `identify.py`, no wires touched | 55 % |
| 2. Case temperature after ten minutes at 2 V, with 1 | sticker or infrared | 35 % |
| 3. Are the arms metal or plastic, with 1 | look at a scratch, or continuity with a meter | 40 % |
| 4. Warming of the winding in two minutes at 2 V, with 1 | `identify.py`, if the MCU's inputs are usable | 44 % |
| 5. Cooling curve of the case, with 1 | infrared and a clock | 53 % |
| 6. Volts at the test point marked 9V, and input current | voltmeter, supply | no change here, but the worst errors of 1 fall from 11 to 6 % |

Reading 1 decides most: below 3 ohm per phase, stop and ask again. The full drive of one motor plus the electronics stays within the
maker's 12 W only above about 6 ohm per phase, which hints that the low end is unlikely.

`readings-example.toml` shows the form, and `identify.readings()` writes its part. `measure.py` replaces the values for 1 and 6, and for the others keeps the samples that agree.

## How the model is made and checked

* **Shape:** boxes and tubes in `hardware.toml`, sized from the published 55 x 55 x 70 mm and the photos of the base. Everything below the base
  is guessed. `cad.py` builds solids with CadQuery and checks that none overlap. Mass is 93 to 111 g, by choice of plastic or metal, against the
  published 95 g.
* **Lumped network:** 27 parts. Copper and bridge resistance rise with temperature. The firmware sets a voltage, so a hot winding
  takes *less* power. Free and forced air, radiation, sun.
* **Heat equation in 3D:** cubes of 1 mm. At 0.5 mm the motor changes by less than 2.5 K. Both models get the same heat, air cooling and joints, so this
  checks heat spreading, not the guesses. The network's motor rise reads up to 1.25 times too low, which is added as an unknown.
* **Checks:** a heated wall and a cooling wall against their formulas, the network against a matrix exponential, energy balance, half steps.
* **Cross-check with the world:** the model puts the base at 45 to 61 degC on a bench. The maker's FAQ says it "becomes very hot" when
  idle. A user reports a pitch motor hot to the touch after a failed update. Neither gives a number.

| Value | Best | Bounds | Kind |
| --- | --- | --- | --- |
| Mass, size, input power, air temperature | 95 g, 55 x 55 x 70 mm, 5 W (peak 12), -10 to 50 degC | | published |
| Motor rail | 9 V | 8.5 to 9.5 | derived: test point name and firmware scale |
| Phase resistance | 10 ohm | 3 to 25 | guessed, from larger hobby motors |
| Torque per ampere, inductance, copper | 0.03 N m/A, 2 mH, 1.7 g | 2 to 4 times either way | guessed |
| Winding to iron | 6 K/W | 2.5 to 15 | guessed, a maxon 20 mm motor lists 2.66 |
| Arms and camera body | plastic or aluminium | even chance | guessed |
| Limits: winding, magnet, bracket | 130, 100, 100 degC | 120 to 155, 80 to 150, 80 to 130 | material classes, part unknown |
| Heater power | 0.5 W | 0.15 to 1.5 | guessed |

Sources with links and dates are in `hardware.toml`. Nobody else's drawings, pictures or documents are copied here.

## Redo the results

`results.json` comes from nine `sample.py stall` runs (`--where bench|hot|flight`, `--axis yaw|roll|pitch`, 3000 samples), one
`sample.py steady --samples 5000`, and `sample.py merge`. The rows for 3 and 4 V come from 1500 samples and are not in the file. The test
`results_are_current` fails when `hardware.toml` has changed since. `identify-results.json` holds the
`identify.py` runs: `--units 80` with `--resolution`, `--rate`, `--rail-measured` and `--readings`, and `--units 60 --fault`.
