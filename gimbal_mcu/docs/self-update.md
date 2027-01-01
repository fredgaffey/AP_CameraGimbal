# Updating the gimbal MCU from the microSD card

Design and simulation only. Nothing here has run on a gimbal. The feature is off by default, and the
first image flashed to a unit should not depend on it.

## Limits that shape the design

* The factory loader listens on USB only, so the first install always needs USB.
* On every power-up the loader jumps to 0x08003800 if the ready word is set. It does not check the
  application. If that code is damaged while the word is set, only SWD recovers the unit.
* The MCU has one flash bank. The CPU stops while a page is erased, so motors must be off.
* The application window is 0x08003800 to 0x0807D7FF, 244 pages of 2 KiB.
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

* **Flash** — Two image areas of up to 244 KiB. There is no previous image after the copy.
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
| 0x08006800 | 238 KiB | Slot A: header page, then the image at 0x08007000 |
| 0x08042000 | 238 KiB | Slot B: header page, then the image at 0x08042800 |

The running image is the *active* one. The other slot holds either the *previous known-good* image or
the *staged* one. A third slot would keep a previous image during a transfer, but would cut each slot to
158 KiB. Updates are accepted only while the active image is confirmed and healthy, so two slots are enough.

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

* **Flash** — 12 KiB of fixed cost. An image can be up to 236 KiB.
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
* Falls back from a confirmed image to the previous one after 3 crashes or 8 unfinished starts.
* Enters the factory loader only if no image is usable, or after 8 crashes or 16 unfinished starts.
  Sixteen short power cycles therefore always reach the loader, whatever the application does.
* Ignores data bus faults while it reads flash, in case a half-written word raises one.

**Journal**

* Each 32-byte record holds the complete state, a sequence number and a CRC. The CRC is written last.
* The valid record with the highest number wins. Only the page without that record is ever erased.
* With no valid record, the stage starts a valid slot, A first.

**Receiver in the application**

* Listens on UART5. Refuses unless the running image is confirmed and healthy and the motors are inactive.
* Accepts one 128-byte block at a time, each with a CRC-32, in order. A repeated block is acknowledged
  and not written again.
* Writes the slot header only after the whole image in flash matches its SHA-256.
* Refuses the running build and the last rejected build.
* Never requests the factory loader, because the loader cannot be served over UART5.

**Trial**

* Motors stay off until the image is confirmed.
* Confirmation needs the board supervisor's healthy state, ten more seconds, and a status query from the
  camera. The query proves that the new image can itself be updated.
* An unconfirmed trial resets itself after 120 seconds, which uses up one start.

**Camera sender**

* Acts only on `A8GIMBAL.TXT`, which names the package, its SHA-256 and `install=yes`.
* Writes `A8GIMBAL_RESULT.TXT` before sending. If that cannot be written and read back, it does not send.
* Allows three attempts for a package. A final result for a package is never retried.
* Sends only while the vehicle is disarmed.

**USB installs**

* The USB image contains the stage, a fresh journal and slot A. Installing it resets all update state.
* Slot images carry no loader marker, so the loader refuses one sent by mistake.
* A stock image overwrites the stage, the journal and slot A, and then runs as before.
