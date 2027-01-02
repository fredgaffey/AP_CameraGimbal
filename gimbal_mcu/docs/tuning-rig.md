# Tuning rig: a gimbal in front of a board

The gimbal looks at a printed board. The computer moves it, measures the picture, changes the gains or the
code, and moves it again. **All of this has run only in simulation.** The firmware of today cannot do it
yet: it lacks the requests listed at the end. Do [first-bench-test.md](first-bench-test.md) and the
polarity test first.

## What to buy or print

| Item | Details |
|---|---|
| Board | `python3 -m gimbal_mcu.rig board board.png`. Print 600 x 440 mm on matt A1, or the nearest size a print shop offers, at 100 %. Glue it flat on glass, aluminium or foam board. Measure: 10 squares are 400 mm |
| Distance | 0.65 m from lens to board. The board then covers about 50 of the camera's 88 degrees, enough for turns of 12 degrees. The A8 has a fixed focus. If the squares look soft, go to 0.8 m |
| Clamp | A heavy stand or a vice on a solid table. The base must not move when the camera does |
| Light | Two LED panels that do not flicker, from the sides, without glare. Enough for an exposure of 4 ms or less |
| Supply | 12 V with a current limit, a little above the highest current of stock |
| Cut-off (needed for unattended runs) | A socket or supply that this computer can switch **without** the gimbal, such as a USB relay in the 12 V line |
| Cables | USB-C for the gimbal, Ethernet for the video. Leave slack, and keep them off the moving part |

**Moving the base repeatably, cheaply:** bolt the gimbal to a plate on one large hobby servo (20 kg cm or
more, about 15 EUR) driven by an Arduino that plays slow sines of 3 degrees at 0.5 to 1 Hz. Turn the
plate by 90 degrees for the next axis. The rig measures how the base really moved, so the servo need not be exact.

**Without one:** the gimbal's own motors give short pushes (`knock`), the same every time. They test
how well a disturbance is held off. You can also rock the base by hand: the score is then the camera's
motion per degree of base motion. Hand motion needs more repeats. Vibration at propeller frequencies
needs a real vehicle or a shaker.

## Order of work

What you do by hand is in **bold**. Without `--real-hardware` every command uses a simulated gimbal.

1. **Print, glue and measure the board. Clamp the gimbal. Put the board upright within a few degrees.**
2. Lens. **Motors off. Hold the board at 30 different places and tilts, still each time**, and save a picture
   of each as PNG at 1920 x 1080 and zoom 1. Then `python3 -m gimbal_mcu.rig calibrate PICTURES`. Expect an error under 0.5 pixels.
3. `python3 -m gimbal_mcu.rig approve BUILD_ID`. It runs the simulation tests, which need the private
   evidence folder (`GIMBAL_A8_EVIDENCE`). A build that has not passed may not run. You give the build ID, so give the one you just tested.
4. First motion: `python3 -m gimbal_mcu.rig run hold --real-hardware "I AM PRESENT"`.
   **Sit beside it with a hand on the supply switch.** Then `knock` and `pan_slow`, then the command `shutter`, which
   pans fast once and finds how long the camera takes from the first to the last row.
5. Compare the current with stock's, and lower the limits in `rig/safety.py` to just above what you see.
6. `... identify`: 20 seconds of sines per axis. **Be present.** It is loud.
7. `... tune`: about an hour. It saves the best gains, and `revert` goes back one step.
8. Change code, test in simulation, `approve` the new build, and repeat from step 4.

Each run is saved in `rig-data/runs` with the firmware build, source version, gains, limits, lens and all
raw data. Do not publish the folder.

## How a change is judged

* Old and new gains run in the order A-B-B-A, so that slow heating cancels. Each motion gets three such blocks.
* A change is kept only if the 95 % interval, widened for the number of changes tried, is all on the better
  side, the gain is at least 2 %, and no motion got more than 10 % worse.
* New gains must keep the margins of `tools/tune_axis.h` on the measured axis, or they never run.
* Three motions are not used while tuning. They decide at the end. If they do not confirm, the old gains return.
  Do not tune on them. If you have looked at them often, change them.

The score is the unsteadiness that a viewer sees, in degrees. Drift, lag and blur are reported beside it.

## How exact it is, in simulation

| Quantity | Error |
|---|---|
| Camera rotation from one still picture | 0.01 degrees |
| Joined with the gyro, during motion | 0.003 to 0.02 degrees |
| Base rotation | 0.08 degrees, set by the encoder steps of 0.09 |
| Clock of the video against the gimbal | 1 to 3 ms |
| Strength of a motor axis | up to 13 % too low, because dry friction hides a part. Below 15 Hz friction dominates |

Errors that the simulation does not have come on top: a board that is not flat, glare, picture compression.

**It cannot measure:**

* fast shake that the gyro does not feel, such as the lens moving in its holder. Blur shows it only roughly;
* the true horizon. Up comes from the gimbal's own accelerometer, and the board may hang crooked;
* slow yaw drift over minutes that the camera and its base make together, and errors of the encoder against the base;
* motor torque and winding temperature. There is no sensor in the motors. The temperature is that of the IMU;
* the exact size of a base movement sideways. Keep the base turning, not sliding.

## Safety

The gimbal checks supply, current, turn rate, temperature, joint range, run time and silence of the
computer (`rig/bench_guard.h`). The computer checks them again, and also lost video, lost telemetry, shaking,
rising heat, rising current and wrong gains (`rig/safety.py`). Any one turns the motors off. After a stop on real hardware
nothing runs until you have looked at it and run `clear`.

If the program ends, crashes or loses the cable, the gimbal turns its motors off after 0.25 s of silence. With
`--power-off COMMAND`, a second process also cuts the supply, even if the first was killed. It cannot help if the
whole computer hangs, but the silence rule can.

**Never unattended:** the first 20 clean runs of any build, sweeps, runs with a moving base, any run without
the cut-off. The program refuses these. **Also never, and the program cannot know it:** updating firmware, a changed motor,
wiring or polarity, limits that were just raised, a gimbal that smells, clicks or is hotter than stock, and
anything on a vehicle with propellers.

## Request to the board firmware

For the bench build only. What exists today: `0x70` status and `0x71` measurements, which the computer asks for
one at a time. They have no demands, targets or even timing, and USB cannot start a motion or set a gain.
The parameters of `gimbal_mcu_link.h` are speed and acceleration limits only. Smallest addition, already running in the simulation:

| Code | Direction | Content |
|---|---|---|
| `0x73` stream | from the gimbal, 200 a second | `Bench_Stream::Payload`, 192 bytes: five records at 1 kHz with gyro, accelerometer, encoders, targets, demands and test signal, and a header with time, state, faults, gains checksum, supply, temperature, currents, control time. 40.8 kB/s |
| `0x74` start | to the gimbal | 19 floats of gains and `Bench_Limits`. Motors must be off. Nothing is stored. Checks the ranges again. Reply: gains checksum, result |
| `0x75` drive | to the gimbal, 50 a second | `Sim_Drive` in `rig/rig_sim.cpp`, 48 bytes: pan rates, goal, test signal. Each one resets the silence timer |
| `0x76` stop | to the gimbal | Motors off. Reply when they are |
| `0x77` sine | from the gimbal | One frame of 16 bytes per test sine: frequency and answer. It must be worked out at 4 kHz, because arm resonances lie above what the stream shows |

* **Time:** `Bench_Stream::add()` is about 60 instructions in a normal tick and 180 in every fourth,
  `Bench_Guard::step()` about 200 once per millisecond. At 144 MHz that is an estimated 1, 2 and 2 us, of 250 us. Counted
  from the compiled code, not timed. The sine adds a sine function and eight multiplications while it runs.
  Sending is done in the USB interrupt, which has the lowest priority.
* **Memory:** 1 kB of flash, 0.4 kB of RAM with a second buffer. The parser keeps only 8 bytes of a request today. It needs 132.
* **Order matters:** the guard runs in the control task, before the demand goes out. Joint angles must come from the raw encoder
  counts: the stabiliser holds its last good angle after a jump, which hides the fault.
* **Not known:** the scale of the current inputs. The limit is in volts at the input until someone measures it.
