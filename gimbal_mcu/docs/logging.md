# Logging of the gimbal MCU

What the gimbal did, and why, ends up in the camera's `.BIN` log. Pilots get the important part in
plain words. `include/apcam/gimbal_mcu_log.h` defines the messages, `drivers/black_box.h` the memory.

```sh
gimbal_mcu/tools/a8_log.py 00000012.BIN --plot signals.png   # timeline and main signals
gimbal_mcu/tests/run_black_box.sh                            # memory, loss, wraparound, words
make -C camera_app gimbal-mcu-log-test                       # camera side, reads a real .BIN
make -f tools/dev.mk gimbal-mcu-port-test CASE=log-no-effect # also log-fault-and-reset, log-own-words
make -f tools/dev.mk gimbal-mcu-usbdev-test CASE=tuning-stream
```

## Path and rates

Control writes one sample a millisecond into a ring of 256, and events into a ring of 64. It never waits.
The camera asks once a second with message `65`. Only then does the MCU send, and only when nothing else waits
for the link. One log frame holds up a later answer by at most 5.4 ms.

| What | Rate | Bytes a second with framing |
| --- | --- | --- |
| Samples | 100 a second, 200 at most | 4200 |
| Loop terms | 25 a second, 100 at most | 2500 |
| State, timing, links | 1 a second | 100 |
| Events | as they happen | |
| Burst around an event: 128 ms before, 128 ms after | 1000 a second, sent afterwards in about 3 s | the rest of 11000 |
| Tuning stream over USB, `73` | 1000 a second | 40800 |

The camera link carries 23040 bytes a second, and the log may use 11000. The full 32000 of 1 kHz samples do not fit,
hence the burst. Without an active `.BIN` log the camera asks for events alone, so messages still come.

## Records

| Record | Content | Units |
| --- | --- | --- |
| `GMF` | `GX..GZ` gyro, mean of 4. `AX..AZ` accelerometer, newest. Without calibration | deg/s, m/s/s |
| `GMT` | `ER EP EY` encoders, `TR TP TY` targets, `VR VP VY` motor voltage, `VA` test signal | deg, V |
| `GML` | Per axis `Ax`: angle error and integral `AE AI`, rate target, error and integral `RT RE RI`, output | deg, deg/s, V |
| `GMS` | State, owner, stop reason, stabiliser state, degraded axes, health, faults, sensor faults, supply, temperature, raw currents | V, degC |
| `GMX` | Overruns, sensor timeouts and rejects, worst control time, tick delay and main loop gap, link frames and errors, lost events | us, cycles |
| `GME` | Events, below. `Run` counts resets since power-up, `Lost` the missing events | |

`Flg`: 1 burst, 2 from before the last reset. `TimeUS` is the camera's clock, as in all other records, so `ATT` and `POS`, which also carry the
autopilot's time, line up with it. `MUS` is the MCU's own clock. For `Flg` 2 and events of an earlier run `TimeUS` is the time of
arrival, and only `MUS` orders them.

| `Code` | Event | `Det` | `Ax` | `Bits` | `V1..V4` |
| --- | --- | --- | --- | --- | --- |
| 1 | Start | 1 after a reset | | reset flags | |
| 2 | Crash | 0, 1, 2 | | cause, address, caller | |
| 3 | State | new | | old | stop reason |
| 4 | Fault | first fault | | all faults | supply, temperature, overruns, sensor timeouts |
| 5 | Fault, per axis | first fault | axis | encoder | joint speed, target, demand just before, camera angle |
| 6 | Axis held or free | 0 free, 1 held, 2 pushed | axis | encoder | as 5 |
| 7 | Command accepted | mode | source | axes, earth axes << 8 | target |
| 8 | Command refused | reason | source | as 7 | target |
| 9 | Owner | new | | old | |
| 10 | Motors off until power-off | | | | |
| 11 | Horizon | 1 doubtful | | | camera angles |
| 12 | Sensor faults | | | all | |
| 13 | Motor protection | | | `TRIP_` bits | supply |
| 14 | Setting written | result | index | | value |
| 15 | Link health changed | overall | | four links | |
| 16 | Stabiliser state | new | | old | |

An unchanged kind of command is logged once a second. Logs hold no unit number and no stored calibration.

## Resets, power cuts and loss

* **Reset, watchdog or crash:** both rings stay in RAM. Every record has a check value, so a half-written or damaged one is left
  out. They go to the camera after the restart, before new bursts.
* **Power cut:** everything the camera has not yet written is gone: about 0.03 s of samples on the link and up to 2 s in the camera, and
  any burst still on its way. Nothing goes to flash.
* **Lost frames:** events are repeated until the camera names the next one. Samples are not. Gaps and `Lost` show both.
* **Full, slow or missing card:** the camera's writer drops records and counts them in `STAT`. The MCU never knows.

## Messages

The camera sends them as `STATUSTEXT` and writes them to the log. If it has no autopilot, the MCU sends them on its own connector.
The same message comes at most every 10 s, and after five in a row one a second. Faults always pass.

## Cost, counted in the emulator

| | Instructions | Where |
| --- | --- | --- |
| Each control pass, 4 kHz | 42 | control |
| Each millisecond | 490 | the lightest of control's four steps |
| Tuning stream, per frame of 5 ms | 4731, mostly the checksum | USB interrupt, which everything else interrupts |

`path-timing` gives control 130 us of 138 and all interrupts of a tick 192 of 203, from 126 and 185 before. These
are estimates from instruction counts. RAM 12.3 KB, and 11.0 KB stay free. `log-no-effect` compares 18000 timer writes, equal to the bit without
the log, with it, flooded and with a stuck link. It gives control the same sample times in all runs. On the part a busier main loop
can delay control by the few microseconds in which it copies shared data, as it did before.

## For the tuning rig

`0x73` with one byte `1` starts the stream for a second. Its frames have the layout of `rig/bench_stream.h` and come from the same
ring. `stop`, `gains_id` and the test signal stay 0 until the bench commands exist. `control_us` is the worst since start and `current`
the present reading, not the largest since the last frame. While the stream runs no burst is kept.

## Not done

* The web page does not show events yet, and the messages are English only. Chinese and Japanese are missing, and need a native check.
* No replay of a log through the controller, and no view of the stack or the estimator's confidence.
* `a8_status.py` does not print events. USB request `78` already returns them.
