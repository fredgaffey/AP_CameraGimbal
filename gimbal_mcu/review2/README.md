# Second independent review of the control core

Base 7de1e82. The findings are fixed since, and every case passes. Simulation only. `run.sh` builds and runs every case. It fails if a case does. Programs are built into
`build/review2` and run from there. The plant is `review/own_plant.h`. Stock means the stock comparison switch
(`stock_heading`), which is this core with stock's estimator and heading law, not stock's binary.

| # | Finding | Place | Command |
|---|---|---|---|
| 1 | GRAVITY_MISMATCH turns healthy motors off in a steady coordinated turn of about 20 to 23 degrees of bank, with vehicle attitude present and an accelerometer that reads 1 % to 3 % low. The 1 g gate compares a mean that is already 1 % low, so the 20 degree limit is inside the gate. | sensor_guard.cpp, `mismatch` in check_motion | `mismatch` |
| 2 | Without vehicle attitude, an accelerometer scale that drifts by 2.2 % in flight closes the gravity gate for good. After 60 s the attitude is declared lost, the target is cancelled and the camera recentres. The reference learns only after 30 s below 2 deg/s, which a panning camera never has. The stock law keeps its target. | estimator.cpp, `weigh` (EXCESS, still_ms_) and `judge` (tired) | `scale_step 1.022 0`, stock: `scale_step .975 1` |
| 3 | A turn of more than 60 s without vehicle attitude, perfect sensors: on rolling out, the attitude can be declared lost and the camera recentres. `accelerating_` ends before the gate does, and the coast time has long run out. | estimator.cpp, `tired` in judge | `rollout 0`, bank 30 for 90 s, roll-out 2 s |
| 4 | A pause of 45 ms while the vehicle rolls, pitches or yaws at 150 deg/s ends in ENCODER_JUMP with the motors off. The jump limit of 64 counts is per tick, whatever the time between ticks. FLIGHT promises recovery up to 50 ms. | sensor_guard.cpp, `jump` in check_raw | `pause` |
| 5 | Arming while the vehicle rocks by 12 degrees, with friction 12 rad/s^2: 4 of 16 healthy starts end in ENCODER_STUCK. What the camera turned while CENTRE rightly held the joint still is charged to the joint when LEVEL begins. | sensor_guard.cpp, `frozen_` is not restarted between centring and stabilising | `start_moving` |
| 6 | A stop sent while LEVEL catches a knock is not complete. hold() returns early, so a pitch target beyond a joint limit stays, and the camera later moves by 30 degrees on its own. Later stops do not help, because Pointing skips a repeated stop. | stabiliser.cpp, `hold`; pointing.cpp, HOLD in `apply` | `hold_level` |
| 7 | After one rejected bump of 0.1 g for 1 s, an accelerometer 3 % low is ignored for about 50 s, and the horizon drifts with the gyro bias. Release needs the mean within 3.5 % of 1 g, which is not relative to the learned reference. Stock has the same release rule. | estimator.cpp, `norm_error_lp_` in schedule_noise | `reject .97` |
| 8 | A horizon that is 8 degrees wrong is corrected within 10 s with a perfect accelerometer, but stays wrong for more than 60 s with one that reads 0.8 % high, and then ends in a lost attitude. The stock law corrects it within 10 s. | estimator.cpp, `wrong_ms_` in weigh | `wrong_horizon 1.008 8 0` |
| 9 | One pause of 45 ms while panning with a locked heading and no vehicle heading leaves the heading 2.7 degrees off, to either side by tick phase. The yaw step of the whole pause is counted twice or not at all. | stabiliser.cpp, `yaw_rate_` in control and yaw_reference | `pause` |
| 10 | Another sender's stop, itself refused with LEASE_HELD, silently swallows the owner's command of the same millisecond. Repeated every millisecond it also starves the lease. | pointing.cpp, `queue` | `queue` |
| 11 | With yaw following, a steady orbit can leave the yaw joint at rest inside one count for 5 s. That is taken for a stuck encoder and the motors go off, 9 s into the turn at the earliest. 2 of 15 banks between 12 and 19 degrees with vehicle attitude, also with 0.3 degrees of roll and pitch wobble. See the limits below. | sensor_guard.cpp, `follows` and FOLLOW_STUCK_MS | `orbit` |
| 12 | docs/gimbal-mcu.md section 4 says that a refused target which takes control ends the other source's motion. The code leaves the owner alone. One of them is wrong. | controller.cpp, end of step | by reading |

Limits: friction and motor gains lie inside the range declared in `tests/random_plant.h`. Finding 11 was run with a steady
yaw rate, and the plant has no encoder noise. Either may hide it in flight.

Suspicion that did not hold: a reversed motor. `opposed` runs random plants, mountings, starts, friction, torque ripple and vehicle
motion. Every reversed motor was stopped, with at most 4.4 degrees of outward travel, and no healthy motor inside the declared range was called
reversed.
