"""Runs one motion under the safety rules, saves everything, and scores it from what was saved."""
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from . import experiments, measure, safety, stream
from .gains import Gains, refusal
from .sim import Drive

STEP_MS = 20
ARRAYS = ("fused", "record", "sines", "timing")      # parts of a result that are not written down
UNATTENDED_AFTER = 20               # clean attended runs with this firmware


class Refused(Exception):
    """The run was not started."""


class Stopped(Exception):
    """A safety rule ended the run. The motors are off."""


def permit(gimbal, motion, unattended, power, history, approved):
    """Raises Refused unless this run is allowed on this gimbal. Simulations always are."""
    if gimbal.simulated:
        return
    if gimbal.firmware not in approved:
        raise Refused(f"firmware {gimbal.firmware} has not passed the simulation tests. Run `approve` first")
    mine = [r for r in history if r["firmware"] == gimbal.firmware and not r["simulated"]]
    if mine and mine[-1]["stop"] and not mine[-1].get("cleared"):
        raise Refused(f"the last run stopped: {mine[-1]['stop']}. Look at the gimbal, then run `clear`")
    if unattended:
        if not power:
            raise Refused("unattended runs need an independent power switch")
        if motion.name.startswith("sweep") or motion.base:
            raise Refused(f"{motion.name} never runs unattended")
        if sum(not r["stop"] for r in mine) < UNATTENDED_AFTER:
            raise Refused(f"unattended runs need {UNATTENDED_AFTER} clean attended runs with this firmware first")


class Store:
    """A folder per session. A run is one .json with its conditions and one .npz with its raw data."""

    def __init__(self, folder):
        self.folder = Path(folder)
        (self.folder / "runs").mkdir(parents=True, exist_ok=True)

    def history(self):
        return [json.loads(p.read_text()) for p in sorted((self.folder / "runs").glob("*.json"))]

    def save(self, info, raw, frame_t, corners):
        number = len(list((self.folder / "runs").glob("*.json"))) + 1
        path = self.folder / "runs" / f"{number:05d}-{info['motion']}"
        seen = [c for c in corners if c is not None]
        np.savez_compressed(f"{path}.npz", raw=np.frombuffer(raw, "u1"), frame_t=frame_t,
                            frame_corners=np.array([0 if c is None else len(c.ids) for c in corners], int),
                            ids=np.concatenate([c.ids for c in seen] or [np.empty(0, int)]),
                            px=np.concatenate([c.px for c in seen] or [np.empty((0, 2))]))
        self.write(f"{path}.json", info)
        return path

    def load(self, path):
        info = json.loads(Path(f"{path}.json").read_text())
        with np.load(f"{path}.npz") as data:
            ends = np.cumsum(data["frame_corners"])
            ids, px = data["ids"], data["px"]
            corners = [measure.Corners(ids[e - n:e], px[e - n:e]) if n else None
                       for e, n in zip(ends, data["frame_corners"])]
            return info, data["raw"].tobytes(), data["frame_t"], corners

    @staticmethod
    def write(path, value):
        temporary = Path(f"{path}.new")
        temporary.write_text(json.dumps(value, indent=1, default=float) + "\n")
        os.replace(temporary, path)

    def best(self):
        path = self.folder / "best.json"
        return Gains.of(json.loads(path.read_text())[-1]["gains"]) if path.exists() else None

    def keep(self, gains, why):
        """A new best. The older ones stay in the list, so that revert() can go back."""
        path = self.folder / "best.json"
        rows = json.loads(path.read_text()) if path.exists() else []
        self.write(path, rows + [dict(gains=gains.values(), why=why, when=time.strftime("%F %T"))])

    def revert(self):
        path = self.folder / "best.json"
        rows = json.loads(path.read_text())
        if len(rows) < 2:
            raise ValueError("nothing to go back to")
        self.write(path, rows[:-1])
        return self.best()


def source_hash():
    def git(*words):
        return subprocess.run(["git", "-C", Path(__file__).parent, *words], capture_output=True, text=True).stdout.strip()
    return git("rev-parse", "HEAD") + ("-changed" if git("status", "--porcelain", "--", "..") else "")


def run(gimbal, motion, gains, limits, lens, store, *, models=None, conditions=None, unattended=False,
        power=None, approved=(), skip=()):
    """One run. Returns (path, analysis). Raises Refused or Stopped; a stopped run is saved as well."""
    why = refusal(gains, models)
    if why:
        raise Refused(why)
    if motion.length() > limits.run_s:
        raise Refused("longer than the run time limit")
    permit(gimbal, motion, unattended, power, store.history(), approved)
    guard = safety.Guard(limits, stream.gains_id(gains.values()), gimbal.neutral, skip)
    reader, raw, stop, drive = stream.Reader(), [], None, Drive()
    dead_man = safety.Dead_Man(power)
    good = False
    try:
        gimbal.start(gains, limits, motion.base)
        began = gimbal.now()
        while stop is None and gimbal.now() - began < motion.length():
            motion.drive(drive, gimbal.now() - began)
            data = gimbal.exchange(drive, STEP_MS)
            raw.append(data)
            n = len(reader.headers)
            reader.feed(data)
            guard.feed(gimbal.now(), reader.headers[n:], reader.records[n:])
            stop = guard.check(gimbal.now(), gimbal.video_age())
            if power and not dead_man.alive():
                stop = stop or "power watcher lost"
        good = stop is None
    finally:
        # Whatever happened, also an error in this program or Ctrl-C. If this cannot reach the
        # gimbal, its own silence rule stops the motors, and the power switch is the third way.
        try:
            raw.append(gimbal.motors_off())
        except Exception:
            good = False
            raise
        finally:
            dead_man.finish() if good else dead_man.cut()
    frame_t, corners = gimbal.video()
    info = dict(motion=motion.name, gains=gains.values(), limits=limits.record(), firmware=gimbal.firmware,
                simulated=gimbal.simulated, source=source_hash(), neutral=list(gimbal.neutral), stop=stop,
                lens=dict(size=lens.size, matrix=lens.matrix.tolist(), distortion=list(lens.distortion),
                          readout_s=lens.readout_s),
                conditions=conditions or {}, when=time.strftime("%F %T"), lost_frames=reader.lost)
    result = None
    if stop is None:
        try:
            result = analyse(motion, lens, b"".join(raw), frame_t, corners, gimbal.neutral)
            info["result"] = {k: v for k, v in result.items() if k not in ARRAYS}
        except ValueError as error:
            info["unusable"] = str(error)
    path = store.save(info, b"".join(raw), frame_t, corners)
    if stop:
        raise Stopped(stop)
    return path, result


def analyse(motion, lens, raw, frame_t, corners, neutral):
    """Everything that is known about a run, from its raw data alone. ValueError when it cannot be used."""
    reader = stream.Reader()
    reader.feed(raw)
    t, record, headers = reader.arrays()
    if not len(t) or reader.lost > 0.02 * len(headers):
        raise ValueError("telemetry is missing")
    t, record = stream.fill_gaps(t, record)
    first = [measure.pose(c, lens) if c else None for c in corners]
    keep = [i for i, p in enumerate(first) if p]
    if len(keep) < 0.6 * len(corners):
        raise ValueError(f"the board was seen in {len(keep)} of {len(corners)} frames")
    rate = measure.gyro_rads(record)
    when = np.array([frame_t[i] for i in keep])
    timing = measure.align(when, [first[i] for i in keep], t, rate)
    # Again, now that the turn rate in each frame is known, to undo the rolling shutter.
    speeds = np.stack([np.interp(timing.gimbal_time(when), t, rate[:, k]) for k in range(3)], 1) - timing.bias
    second = [measure.pose(corners[i], lens, timing.mount.T @ w) for i, w in zip(keep, speeds)]
    good = [k for k, p in enumerate(second) if p]
    timing = measure.align(when[good], [second[k] for k in good], t, rate, 0.1 + abs(timing.offset_s))
    fused = measure.level(measure.fuse(when[good], [second[k] for k in good], timing, t, record, neutral), record)
    current = headers["current"] * safety.SENSE_V
    return dict(**experiments.score(motion, fused, record, t[0]), sigma_deg=np.degrees(fused.sigma_rad),
                offset_s=timing.offset_s, offset_sigma_s=timing.offset_sigma_s, jitter_s=timing.jitter_s,
                frames=fused.frames, seen=len(keep) / len(corners), current=float(current.mean()),
                temperature_c=float(headers["temperature_raw"][-1] / 132.48 + 25), control_us=int(headers["control_us"].max()),
                fused=fused, record=record, sines=np.array(reader.sines, float),
                timing=timing)


def find_readout(lens, raw, frame_t, corners, neutral):
    """Time from the first to the last row of the picture, from a run with fast turns."""
    result = analyse(experiments.ALL["pan_fast"], lens, raw, frame_t, corners, neutral)
    fused, timing = result["fused"], result["timing"]
    rate = measure.gyro_rads(result["record"]) - timing.bias
    when = timing.gimbal_time(np.asarray(frame_t))
    speed = np.stack([np.interp(when, fused.t, rate[:, k]) for k in range(3)], 1)
    fast = [i for i, c in enumerate(corners) if c and np.linalg.norm(speed[i]) > 0.3]
    return measure.fit_readout([corners[i] for i in fast], lens, [timing.mount.T @ speed[i] for i in fast])
