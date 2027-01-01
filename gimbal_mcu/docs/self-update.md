# Updating the gimbal MCU from the microSD card

Design and simulation only. Nothing here has run on a gimbal. The feature is off by default, and the
first image flashed to a unit should not depend on it. The same updater also takes packages over the
network: [network-update.md](network-update.md).

## Limits that shape the design

* The factory loader listens on USB only, so the first install always needs USB.
* On every power-up the loader jumps to 0x08003800 if the ready word is set. It does not check the
  application. If that code is damaged while the word is set, only SWD recovers the unit.
* The MCU has one flash bank. The CPU stops while a page is erased, so motors must be off.
* Images must end before 0x0807C000, which leaves 241 pages of 2 KiB. Two pages of saved settings follow,
  then the plain build's guard page at 0x0807D000.
* The loader keeps its ready word when a new transfer starts. Overwriting a finished image before a
  restart and then losing power leaves a unit that only SWD recovers.
* Stock images are linked at 0x08003800 and use up to 256,552 bytes. They install over USB only.

## Options

### (a) Staging area and a copy routine in RAM

The application receives the new image into the upper half of the window, checks it, then runs a RAM
routine that erases the lower half and copies the image there.

| Power lost during | State left | Recovery |
| --- | --- | --- |
| Receive or check | Old application intact | None needed |
| Erase of the first page, ready word still set | The loader jumps to erased or partial code on every boot | **SWD** |
| Copy of any later page, ready word still set | New vectors with missing code | **SWD** |
| Any copy step, ready word cleared first | Loader waits | USB |
| Restoring the ready word | Loader waits, or the new image runs | USB, or none |
| First starts of the new image | New image only. The old one is gone | USB if its guard runs, otherwise **SWD** |

* **Flash** — Two image areas of up to 240 KiB. There is no previous image after the copy.
* **Code** — About 1 KiB plus the receiver.
* A copy that resumes after power loss needs code at 0x08003800 that is never erased. That is option (b).

### (b) Fixed first stage with two image slots

A first stage at 0x08003800 is written over USB and never changed again. It chooses between two
slots. Images run in place, so nothing is copied after the check. A package therefore holds the same
firmware linked twice, once for each slot.

| Address | Size | Use |
| --- | ---: | --- |
| 0x08003800 | 8 KiB | First stage, with the loader's device marker |
| 0x08005800 | 4 KiB | Journal, two pages |
| 0x08006800 | 234 KiB | Slot A: header page, then the image at 0x08007000 |
| 0x08041000 | 234 KiB | Slot B: header page, then the image at 0x08041800 |
| 0x0807B800 | 2 KiB | Spare |
| 0x0807C000 | 4 KiB | Saved settings. Both images use them, and no update step changes them |
| 0x0807D000 | 2 KiB | Guard page of the plain build. Not used here |

The running image is the *active* one. The other slot holds either the *previous known-good* image or
the *staged* one. A third slot would keep a previous image during a transfer, but would cut each slot to
156 KiB. Updates are accepted only while the active image is confirmed and healthy, so two slots are enough.

| Power lost during | State left | Next start |
| --- | --- | --- |
| Journal record that retires the previous image | Old or new record | Active image |
| Erase of the old slot header | Header valid or invalid | Active image |
| Erase or write of image pages | No valid header in the slot | Active image |
| Whole-image check | No valid header | Active image |
| Header write | Header invalid, or valid without a trial record | Active image |
| Journal record that starts the trial | Old or new record | Active image, or the checked new image on trial |
| Journal page change | The newest record is in the other page | As that record says |
| Trial start | One start is counted at most | Trial image, or the previous image after three starts |
| Confirmation record | Old or new record | Trial continues, or the new image is active |
| Return to the factory loader | Ready word set or cleared | First stage repeats the decision, or the loader waits |

* **Flash** — 12 KiB of fixed cost. An image can be up to 232 KiB.
* **Code** — See [Results](#results).

### Decision

**Option (b).** Option (a) has a step where power loss needs SWD. In option (b) no update step writes the
code that the loader jumps to.

## Rules

**First stage**

* Uses no interrupt, clock change or peripheral except flash and the watchdog.
* Checks the header, size, board, link address, stack pointer, all 128 vectors and SHA-256 at every start.
* Counts a start in the journal before it jumps. A trial image that cannot be counted is not started.
* Gives a trial image three starts of any kind, then returns to the active image for good.
* Falls back from a confirmed image to the previous one after 3 crashes or 8 unfinished starts. A crash
  needs evidence: a recorded fault or a watchdog reset. Crashes after the image was healthy count too.
  Ten good minutes in one run clear the count.
* Reads an image or header up to three times before it calls it damaged.
* Clears the ready word before it enters the loader, so a transfer that is cut off can be repeated.
* Enters the factory loader only if no image is usable, or after 8 early crashes or 16 unfinished
  starts. A start that ends within 4 seconds is always unfinished, so sixteen of them reach the loader. The
  power must stay on for about 2 seconds each time, because the start is counted after the image check.
* Ignores data bus faults while it reads flash, in case a half-written word raises one.

**Journal**

* Each 32-byte record holds the complete state, a sequence number and a CRC. The CRC is written last.
* The valid record with the highest number wins. Only the page without that record is ever erased.
* The stage leaves 4 free records in the page. The application's healthy mark never erases a page while
  the motors run.
* If the journal cannot be written, crashes are counted in RAM, and 8 of them still reach the loader.
* With no valid record, the stage starts the valid slot that was confirmed last. Marks after each slot's
  header record the confirmation and a later failure. An image marked as failed is not started.

**Receiver in the application**

* Listens on UART5. Refuses unless the running image is confirmed and healthy, the motors are inactive
  and the supply is above 10 V.
* Accepts one 128-byte block at a time, each with a CRC-32, in order. A repeated block is acknowledged
  and not written again.
* Writes the slot header only after the whole image in flash matches its SHA-256.
* Refuses the running build and the last rejected build. It accepts any other build, also an older one.
* Makes the next start a trial only when the camera asks for it after the check. Arming, a lost camera or
  a restart before that ends the session and keeps the running image.
* Drops an incomplete frame after 50 ms of silence.
* Never requests the factory loader, because the loader cannot be served over UART5.

* Shares UART5 with the camera link. Each side ignores the other's frames.

**Motors**

* One flag holds the motors from the start of a trial to its confirmation, and from BEGIN to the end of a
  session. The sensor interrupt, which alone drives them, checks it each time.
* BEGIN sets the flag first and then looks whether the motors run, so they cannot start before an erase.
* Settings are erased only at start, before the motors can run. They are written only while motors are off.
* The healthy mark and the later reset of the crash count may be written with motors running, one word at a
  time. Neither erases a page then.

**Trial**

* Motors stay off until the image is confirmed.
* Confirmation needs the board supervisor's healthy state, ten more seconds, and an update request from the
  camera that names the running build. The image must recognize and refuse it. That exercises the link and
  the header check of the new image, but not its flash writes.
* An unconfirmed trial resets itself after 120 seconds, which uses up one start.

**Camera sender**

* Acts only on `A8GIMBAL.TXT`, which names the package, its SHA-256 and `install=yes`.
* Writes `A8GIMBAL_RESULT.TXT` before sending. If that cannot be written and read back, it does not send.
* Allows three attempts for a package on one gimbal. A final result is never retried, but the same card
  can update another gimbal. After the last attempt it still records what the gimbal runs.
* Treats a damaged or missing package as incomplete. Copying it to the card again is enough.
* Sends only while the vehicle is disarmed.

**USB installs**

* The USB image contains the stage, a fresh journal and slot A. Installing it resets all update state.
* Slot images carry no loader marker, so the loader refuses one sent by mistake.
* The host must not start a second transfer until the gimbal has restarted. The sender in
  `gimbal_mcu/tools/a8_loader_protocol.py` refuses to.
* A stock image overwrites the stage, the journal and slot A, and then runs as before.

## Guard page

| Event | Page 0x0807D000 |
| --- | --- |
| Captured stock unit | All zeros, not erased flash. The plain build erases it at its first start |
| Stock installed over USB, then run | Unchanged. The loader erases only the pages it receives |
| The same plain build installed again | Old marks do not count, because its guard closed them before it entered the loader |
| Self-update build installed or updated | Unchanged and not read |

## Results

Counts for the joined image are in [self-update-results.md](self-update-results.md).
All cases and controls pass in Unicorn. Every start goes through the original loader 0.2.1.

| Check | Result |
| --- | --- |
| Power cut before, during and after each of the 5,400 flash operations in one update, including all 12 erases | 16,732 cuts, with the smaller image before the integration. Each start ran one of the two intact images. None ended in the loader |
| Cuts inside the first stage's own journal writes, with 11 journal fill levels | The trial always ended within its three starts |
| Images that crash, hang, never become healthy or never hear the camera | Rolled back after three starts, and not installed again |
| Damaged, short, repeated and early blocks, and a link that loses or damages about one message in ten | Nothing wrong was written. The update completed |
| Stock installed over USB on top of an update, then the replacement again | Worked. Loader and saved pages unchanged |
| One wrong read of the image, header or journal; lost or worn journal; late hangs; arming after the check | Handled as the rules say. These cases came from an independent review |
| Controls with one safety rule removed | Each made its test fail for the expected reason |

Most cases use a build with shorter waits. An update from a card was also run with the real times.

| Size | Bytes |
| --- | ---: |
| First stage | 4,080 of 8,192 |
| Added to the application | about 4,000 |
| USB image now | 116,688 |

The default build is unchanged except for its 20-byte build ID. The test takes about 10 minutes with four
processes.

## What still needs USB or SWD

| Failure | Recovery |
| --- | --- |
| First install, and any change to the first stage | USB |
| Both slots unusable: the active image fails while the other slot is empty, rejected or partly written | USB |
| A confirmed image that runs and talks to the camera but controls the motors badly | Install a corrected package, or USB |
| Defect or flash damage in the first stage | SWD |
| Application code that erases the first stage by mistake | SWD |
| A careless host overwrites a finished USB image before a restart, and power fails | SWD |

Motors stay off during a trial, so the trial says nothing about motor control.

## Security

* **Anyone who can write the card can install firmware.** SHA-256 detects damage, not a forged package.
  Packages are not signed.
* **Downgrades are accepted.** An older package installs like a newer one, including one with known defects.

## Only hardware can confirm

* Real flash behavior on power loss. Simulation leaves random bits in the interrupted word or page.
  Weak bits that read differently later are not modelled. Neither is a bus fault on a half-written word.
* That RAM and the reset flags survive resets and the loader as modelled.
* The UART5 link to the camera at speed, and whether the camera keeps power while the gimbal restarts.
* Erase time, which must stay well below the application's 0.1 second watchdog.
* The time the first stage adds to each start. Instruction counts give at least 0.3 s for the present
  21 KB image of that time and 3 s for a full slot, so 1 to 2 s for the joined image of 102 KB.
* The USB transfer itself, and the replacement application.

## Recommendation

Use option (b) for later updates, but not for the first image. Prove the plain build on a bench unit first,
then the first stage with SWD at hand. Until then, update over USB.

Card updates are not safer than USB in general. They are safer only if power is lost during a transfer,
because the running image is never overwritten. Against that, every start depends on one more piece of
code, and anyone who can write the card can change the firmware.

## Run it

```sh
A8_MCU_IMAGE=/path/to/full-512KiB.bin GIMBAL_MCU_PYTHON=/path/to/python \
  make -e -f tools/dev.mk gimbal-mcu-selfupdate-test
```

`gimbal_mcu/tests/selfupdate/cluster.py` runs the same cases and the exhaustive sweeps on the compute
cluster. Build the images with `make -f gimbal_mcu/selfupdate/build.mk`, then make the USB image, package and
manifest with `gimbal_mcu/tools/selfupdate_package.py`. The camera sender is not linked into a camera build.
