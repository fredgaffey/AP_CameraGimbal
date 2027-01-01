# Gimbal updates over the network

Simulation only. Nothing here has run on a camera or a gimbal. It is off by default: normal builds do not
contain it. Build the camera app and the web server with `GIMBAL_UPDATE=1` to include it. The gimbal must
already run the slot build, which needs USB once ([self-update.md](self-update.md)).

The network only replaces the walk to the camera with the card. The web server stores the upload. The camera
app then gives it to the card updater, unchanged, with the same transfer, trial and rollback. The gimbal has no
second way to be updated.

## Use

* **Web page:** Status, then *Update the gimbal firmware*, or `/gimbal/update`. Choose `A8GIMBAL.PKG` for the
  gimbal, or a `.a8up` file for the gimbal and the camera. The page shows both versions.
* **Command:** `gimbal_mcu/tools/gimbal_push.py CAMERA push FILE`. Also `back`, `status` and `dev`. It waits for the
  result. The exit code is 0 only if the new firmware is confirmed.
* **Both halves:** `gimbal_mcu/tools/joint_update.py A8GIMBAL.PKG CAMERA.bin release.a8up --camera-version X`,
  where X is the version that the new camera firmware reports.

Uploads are kept in `gimbal-update` on the card, with the running gimbal package and the one before it. Without a
card they are in camera memory. Then a file for both halves is refused, and a restart of the camera loses the
earlier package and the counter.

## Rules

* One update at a time, of any kind. A second browser is refused, and so is the camera's own upgrade.
* Refused while the vehicle is armed or the gimbal motors are on. A vehicle last heard of as armed counts as
  armed, however long ago that was.
* Refused while the vehicle state is unknown, unless the user confirms that for this one update. A disarmed
  vehicle becomes unknown after 5 seconds of silence.
* The vehicle is checked before the upload, after it, and before every block. Arming stops the transfer.
* A cut or refused upload leaves no file and changes nothing.
* The gimbal keeps its motors off until the new image is confirmed healthy. If that does not happen, it goes back
  by itself.
* After a restart the camera only asks the gimbal how a cut-off transfer ended. It does not send it again by itself.
* If the gimbal does not answer at the end, the result says that the outcome is uncertain.

## Both halves

1. The whole file is checked, including both SHA-256 sums. It names the version of the camera and gimbal link that
   it needs. Another version than the running camera's is refused.
2. The gimbal half is installed and confirmed. If it fails, the camera half is thrown away.
3. The camera half goes to the card under the name that the boot loader installs, and the camera restarts.
4. If the camera does not start with the version named in the file, the gimbal gets its earlier package again.

Between steps 2 and 4 the new gimbal works with the earlier camera firmware, which is why step 1 compares the link.
If the card has no earlier gimbal package, step 4 cannot be done. The result then says which version each half runs.
Restoring is the one thing that the camera does by itself after a restart. It waits 30 seconds for the vehicle
to report its state first.

## Tuning loop

```
export A8_WEB_PASSWORD=...
python3 gimbal_mcu/tools/gimbal_push.py CAMERA dev --motors-off --vehicle-unknown --json
python3 gimbal_mcu/tools/gimbal_push.py CAMERA back --motors-off --vehicle-unknown --json
```

`dev` builds this checkout, pushes it, waits until it is confirmed and reports the running build and the time of each
step. `--vehicle-unknown` is for a bench without an autopilot. A tuning script can also import `Camera` from it.

Expected time on hardware, estimated from the link speed and the rules, not measured: 10 s for the transfer of a
102 KB image at 230,400 baud, 1 to 2 s for erasing, 1 to 2 s for the start, and about 15 s until the image is
confirmed. Together that is about half a minute, plus the build.

**Flash wear.** Each update erases one slot once, and the slots take turns. This assumes 10,000 erase cycles for each
page, which is a usual figure but was not checked against the N32G4FR data sheet. That allows about 20,000 updates. At 100 a
day that is 200 days. Pushing the build that already runs writes nothing. The page and the command show the number of
updates, kept on the card for each gimbal. It counts attempts, also ones that failed. It misses updates
made with another card or from the card itself, so after changing cards it is too low.

Change settings through the parameters where that is possible. They need no update.

## Security

* The same login and CSRF token as the camera upgrade. The page and the command warn while the default
  password is set. The login travels over plain HTTP, so anyone who can listen on the network can read it.
* Never open this page to the internet. Do not forward a port to it. Use a VPN to reach the camera from elsewhere.
* Whoever can log in can install any firmware, also an old or a harmful one. The checks find damage, not intent.

**Signing, proposed and not built.** The release computer signs each package with an Ed25519 key. The camera app
holds the public key and refuses a network update without a valid signature.

* It protects against a changed download, and against someone who has the web password but not the key. It does not protect
  against someone who can log in to the camera as root, replace its firmware, or reach the card or the USB port. An old
  signed package stays valid unless the camera also keeps a lowest accepted version.
* The private key lives on one computer or a hardware key, never in the repository or on the camera. The camera holds
  two public keys: the one in use, and a spare whose private half is kept offline.
* After losing the key, sign with the spare one and ship a camera firmware with a new pair. After losing
  both, install from the card in the hand: the card route would stay unsigned, because holding the card already gives
  that power. So a lost key never locks the owner out.
* Camera firmware needs the same check, or an attacker simply replaces the part that checks.
* The tuning loop needs its own key on the developer's computer, or a setting on the camera that allows unsigned builds.

## Tests

`make -f tools/dev.mk gimbal-update-test` runs the real web server and camera app against `sitl/gimbal_update_sim.py`, a model
of the gimbal's update rules. The real gimbal code is tested against the same card updater in
`gimbal_mcu/tests/selfupdate`. `make -f tools/dev.mk gimbal-update-mutants` removes one rule at a time and
requires the matching case to fail. Results are in [self-update-results.md](self-update-results.md).

## Not done

* The real gimbal image has not been driven through the web server and camera app in one test.
* The boot loader's part in a camera update is played by the test.
* A full ARM build with `GIMBAL_UPDATE=1`, and everything on hardware.
* The page is in English only.
