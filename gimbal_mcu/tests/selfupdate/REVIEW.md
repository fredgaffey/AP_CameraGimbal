# Independent review of the self-update prototype

Offline review of e01ce07. Product code was not changed.

**Result** — The first stage survived every simulated power cut. The claim "safer than updating over USB" holds
only for power loss during a transfer. The failing cases in `review_cases.py` show new ways to need USB or SWD.

## Flash model

`review_flash.py` is independent of `rig.py`. Cuts leave weak bits that change between reads or settle later,
half-programmed words and partly erased pages. It starts at the first stage, and models the loader's ready-word check
and the application's journal use in Python.

| Run | Chains | Starts of a damaged image, loader entries, or more than three trial starts |
| --- | ---: | ---: |
| Cut in one recorded update, then up to 14 starts with more cuts | 4,725 | 0 |
| Nearly full journal pages | about 6,000 | 0 |

* Two distinct page chains were flagged. Both were traced to the documented fallback after 8 unfinished starts.
* A stage that erases the newest journal page was detected. A stage without the journal CRC was **not** detected in
  a small run, so the model does not show that the CRC is needed.
* Transient misreads of intact flash are separate. They fail in `review_cases.py`.

## Mutations

63 ran: 13 caught, 50 missed. Each ran 35 scenarios and left out four that need stock code: `usb_routes`,
`guard_page_across_stock`, `second_transfer_before_restart` and `loader_refuses_slot_image`.

**Unmutated control: not run as a full set.** Only `crash_rolls_back` and `card_rules` were run unmutated, and passed.
The missed mutations passed all 35 scenarios, so those scenarios can pass in this setup.

Judgements come from reading the code, not from tests. `gap`: a test should catch it (30). `low`: small or unlikely effect (13).
`equivalent`: no effect expected, or covered by another check (7).

| Missed mutation | Line | Judgement | Reason |
| --- | --- | --- | --- |
| `stage_fallback_unfinished_9` | stage.cpp:22 | gap | the limit of 8 is not pinned |
| `stage_no_watchdog_feed` | stage.cpp:38 | gap | a full slot takes 3 s or more against a 5 s watchdog |
| `stage_reject_keeps_previous` | stage.cpp:51 | gap | a rejected slot could be chosen as the fallback |
| `stage_reject_keeps_starts` | stage.cpp:50 | equivalent | starts is read only with a candidate, and the receiver sets it to 0 |
| `stage_watchdog_flag_ignored` | stage.cpp:103 | equivalent | the modelled loader clears every flag after a watchdog reset; unproven on hardware |
| `stage_watchdog_needs_flag` | stage.cpp:103 | gap | watchdog crashes of a confirmed image would not count |
| `stage_ending_not_cleared` | stage.cpp:105 | gap | an old fault mark would turn later supply dips into crashes |
| `stage_cookie_check_ignored` | stage.cpp:99 | equivalent | second check of the same RAM cookie |
| `stage_fallback_keeps_crashes` | stage.cpp:143 | low | the previous image would start with three crashes already counted |
| `stage_always_warm` | stage.cpp:61 | low | affects only the retained fault record |
| `stage_uncounted_confirmed_refused` | stage.cpp:151 | gap | behaviour with a worn journal alone is not tested |
| `store_used_record_overwritten` | store.cpp:192 | equivalent | flash_write refuses a used word; only a torn, partly blank record differs |
| `store_equal_sequence_last_wins` | store.cpp:104 | low | ties need a record that reads invalid once and valid later |
| `store_no_inverse` | store.cpp:101 | equivalent | the CRC covers the sequence |
| `store_active_range` | store.cpp:102 | equivalent | defence behind the CRC |
| `store_candidate_range` | store.cpp:103 | equivalent | defence behind the CRC |
| `store_one_try_after_erase` | store.cpp:201 | low | needs a bad word in a fresh page |
| `store_erase_not_verified` | store.cpp:141 | gap | no test has a failed page erase |
| `store_erase_once` | store.cpp:139 | low | no test has an erase that works the second time |
| `store_programs_used_word` | store.cpp:159 | gap | no test offers a used word |
| `store_bus_faults_not_ignored` | store.cpp:118 | gap | the rig never raises a bus fault on a flash read |
| `store_closed_slot_writable` | store.cpp:35 | gap | no test calls the store with the slot closed |
| `store_vector_past_end` | store.cpp:226 | gap | no test image has a vector past its end |
| `store_vector_even` | store.cpp:226 | gap | no test isolates an even vector |
| `store_stack_alignment` | store.cpp:221 | gap | no test isolates a misaligned stack |
| `store_loader_keeps_cookie` | store.cpp:272 | low | affects only the next warm-start decision |
| `store_loader_no_overwrite` | store.cpp:269 | gap | no test has a failed ready-page erase |
| `store_erase_when_busy` | store.cpp:40 | low | the following program step also checks busy |
| `receiver_previous_stays_ok` | receiver.cpp:122 | low | the erased header also stops that fallback; the record itself is not checked |
| `receiver_retire_failure_ignored` | receiver.cpp:127 | gap | no test has a failed journal write in BEGIN |
| `receiver_confirm_keeps_counts` | receiver.cpp:335 | low | old counts would carry into the new image |
| `receiver_confirm_failure_ignored` | receiver.cpp:338 | gap | no test has a failed confirmation record |
| `receiver_no_session_timeout` | receiver.cpp:373 | gap | an abandoned session would hold the motors off |
| `receiver_no_feed_before_begin_erase` | receiver.cpp:131 | gap | erase time against the 0.1 s watchdog is not tested |
| `receiver_no_feed_before_page_erase` | receiver.cpp:159 | gap | as above |
| `receiver_trial_allows_motors` | receiver.cpp:347 | gap | motor hold is not tested; the test builds have locked motors |
| `receiver_session_allows_motors` | receiver.cpp:347 | gap | as above |
| `receiver_motors_not_held` | receiver.cpp:383 | gap | as above |
| `receiver_abort_drops_ready` | receiver.cpp:222 | low | ABORT after the check is not tested |
| `receiver_heard_before_healthy` | receiver.cpp:218 | gap | a query before health would count |
| `receiver_no_handoff_is_confirmed` | receiver.cpp:53 | low | the stage always writes a handoff |
| `receiver_old_supply_reading` | receiver.cpp:88 | gap | a stopped ADC is not tested |
| `receiver_gate_begin_only` | receiver.cpp:228 | gap | motors that start during a transfer are not tested |
| `receiver_activate_not_gated` | receiver.cpp:228 | gap | motors that start before ACTIVATE are not tested |
| `receiver_restart_motors_on` | receiver.cpp:316 | gap | outputs at the restart are not tested |
| `receiver_healthy_ignores_slot` | receiver.cpp:411 | low | a healthy trial would clear the active image's counts |
| `sender_no_read_back` | camera_sender.cpp:93 | gap | no test has a card that drops a write |
| `sender_builds_may_differ` | camera_sender.cpp:181 | gap | no test package mixes two builds |
| `sender_reply_sequence_ignored` | camera_sender.cpp:133 | gap | no test has a late reply |
| `sender_no_abort` | camera_sender.cpp:372 | low | the session timeout also ends the session |

Caught: `stage_trial_starts_4`, `stage_fallback_crashes_4`, `stage_loader_crashes_9`, `stage_loader_unfinished_17`, `stage_no_lost_journal_choice`, `stage_interrupts_on`, `stage_image_not_checked_again_on_fallback`, `store_program_not_verified`, `receiver_confirm_without_previous`, `sender_armed_during_transfer`, `sender_activates_while_armed`, `sender_no_image_hash`, `sender_reply_crc_ignored`.

## Defects

No defect was found after the first report. The first report's defects are the failing cases in `review_cases.py`.

Not checked: real hardware, flash bus faults or ECC, and builds with real times.

## After the review

The sections above describe e01ce07. The failing cases are now permanent scenarios in `scenarios.py`, and
`review_cases.py` is gone. `review_mutations.py` also runs unmutated code and the store without the journal
CRC. `torn_record_needs_its_crc` shows why the CRC is needed.

The full unmutated control has not passed yet: `card_rules` failed in both runs. Mutations stopped only by
`card_rules` in group `gsu-review-mutants-b` are therefore undecided and must be run again.

## Run it

Set `A8_MCU_IMAGE`, and run any scenario with `run.py` first to make the builds.

```sh
python -B gimbal_mcu/tests/selfupdate/run.py [SCENARIO ...]
python -B gimbal_mcu/tests/selfupdate/review_mutations.py OUT_DIR [NAME ...]
```

Cluster groups: `gsu-review-flash2`, `gsu-review-pages`, `gsu-review-mutants`.
