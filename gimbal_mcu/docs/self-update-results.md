# Results of the card-update tests

Simulation only. Nothing here has run on a gimbal. The rules and limits are in [self-update.md](self-update.md).

Date: 2 January 2027.

## Full suite

Commit c501ed6, which includes gimbal-mcu-integration 3ed9346. Cluster group `gimbal-selfupdate-0102-082029`.

| Part | Passed | Failed | Not run |
| --- | ---: | ---: | ---: |
| Scenarios, and the sweeps of cuts while the first stage decides and during an update | 124 | 0 | 0 |
| Real waiting times: one update from a card, and one image that never answers | 2 | 0 | 0 |
| Controls with one rule removed, which must fail | 31 | 1 | 0 |
| **All** | **157** | **1** | **0** |

* `guard_page_across_stock` passed.
* The failure is the control `partial_frame_kept`. Its test no longer noticed the removed rule, because the camera now
  repeats its first request for longer. Commit 49e7c94 tests the rule directly. The control and its scenario then
  passed on deb. The full suite was not run again at 49e7c94, which changes tests only.
* The update sweep cuts power at every erase, journal word and header word, and at one image word in 16.

## Unmutated controls

Each runs the mutation set, 70 scenarios, without a change.

| Control | Commit | Passed | Failed | Left out |
| --- | --- | ---: | ---: | --- |
| `unmutated_stage` | c501ed6 | 70 | 0 | Power-cut shares 1 to 7 and the cases that need stock code |
| `unmutated_receiver` | c501ed6, with a fix to the mutation tool | 70 | 0 | The same |

## Mutations

Not finished. 78 mutations of 49e7c94 go to the cluster one by one, group `gsu-mutants-quick`. Each first runs 46
quick cases. Of the 24 finished so far, 17 were caught and 7 survived. The survivors still need the 24 slow cases, so
they are not yet counted as gaps. Results of the earlier group do not count, because its own control failed.

## Updates over the network

Run on deb against the gimbal model in `sitl/gimbal_update_sim.py`, with the real web server and camera app.

| Part | Passed | Failed | Not run |
| --- | ---: | ---: | ---: |
| Cases, `gimbal-update-test` | 22 | 0 | 0 |
| Rules taken out, `gimbal-update-mutants`: caught by the named case | 28 | 0 | 0 |

* After the full run, one redundant piece of the upload code was removed. The cases that touch it (`refusals`, `cut_upload`,
  `full_disk`) were run again and passed.
* Three rules were first missed or did not build. Their tests were made stricter and run again alone.
* The page was also driven in a browser by hand-written script: install, go back, and a refusal while armed. That script is not in
  the repository.
* `gimbal_push.py dev` built the real package in 4 s. Its push was only tested with small artificial images.

## Open

* The rest of the mutations, and the slow cases for the survivors.
* A full run of the card suite at a commit that includes gimbal-mcu-integration dc343b6, which is now merged.
* The flash damage review (`review_flash.py`) with the present slot layout.
* The start delay. The first stage checks the whole image, now 102 KB, at every start. That adds an estimated 1 to 2 s, also
  after a reset in flight. It has not been measured.
* What network-update.md lists under "Not done", and self-update.md under "Only hardware can confirm".
