"""python3 -m gimbal_mcu.rig COMMAND. See gimbal_mcu/docs/tuning-rig.md. Simulated unless told otherwise."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

import cv2
import numpy as np

from . import experiments, hardware, measure, runner, safety, sim, tune
from .gains import STOCK

ROOT = Path(__file__).resolve().parents[2]
TESTS = (["python3", "-m", "gimbal_mcu.tests.run_stabiliser"], ["python3", "-m", "unittest", "gimbal_mcu.rig.test_rig"])


def approved(folder):
    path = folder / "approved.json"
    return json.loads(path.read_text()) if path.exists() else {}


def lens_file(folder):
    saved = json.loads((folder / "lens.json").read_text())
    return measure.Lens(tuple(saved["size"]), np.array(saved["matrix"]), np.array(saved["distortion"]),
                        saved["readout_s"], saved["rms_px"])


def save_lens(folder, lens):
    runner.Store.write(folder / "lens.json", dict(size=lens.size, matrix=lens.matrix.tolist(), distortion=list(lens.distortion),
                                                  readout_s=lens.readout_s, rms_px=lens.rms_px))


def main(argv=None):
    top = argparse.ArgumentParser(prog="rig", description=__doc__)
    top.add_argument("command", choices=("board", "calibrate", "shutter", "run", "identify", "tune", "approve", "clear", "revert", "list"))
    top.add_argument("name", nargs="?", help="board: file. run: motion. calibrate: image folder. approve: build ID")
    top.add_argument("--folder", type=Path, default=Path("rig-data"), help="results. Not for publishing")
    top.add_argument("--real-hardware", default="", metavar="WORDS", help=f'"{hardware.ALLOW}". Without it all is simulated')
    top.add_argument("--unattended", action="store_true")
    top.add_argument("--power-off", default="", metavar="COMMAND", help="cuts the supply without help of the gimbal")
    top.add_argument("--video", default="rtsp://192.168.144.25:8554/video1")
    top.add_argument("--neutral", type=int, nargs=3, default=sim.NEUTRAL, help="encoder counts of roll, pitch, yaw")
    top.add_argument("--base", action="store_true", help="include the motions that need a moving base")
    top.add_argument("--blocks", type=int, default=3, help="A-B-B-A blocks per motion")
    top.add_argument("--seed", type=int, default=0, help="which simulated gimbal")
    a = top.parse_args(argv)
    store = runner.Store(a.folder)
    if a.command == "board":
        cv2.imwrite(a.name or "board.png", measure.board_image(8))
        print("Print at exactly 600 x 440 mm and measure: 10 squares are 400 mm.")
    elif a.command == "calibrate":
        images = [cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in sorted(Path(a.name).glob("*.png"))]
        lens = measure.calibrate([measure.find_corners(i) for i in images], images[0].shape[::-1])
        save_lens(a.folder, lens)
        print(f"{lens.rms_px:.2f} px, focal length {lens.matrix[0, 0]:.1f} px")
    elif a.command == "approve":
        for command in TESTS:
            subprocess.run(command, cwd=ROOT, check=True)
        store.write(a.folder / "approved.json", {**approved(a.folder), a.name: runner.source_hash()})
    elif a.command == "clear":
        last = sorted((a.folder / "runs").glob("*.json"))[-1]
        store.write(last, {**json.loads(last.read_text()), "cleared": True})
    elif a.command == "revert":
        print(store.revert())
    elif a.command == "list":
        for r in store.history():
            print(r["when"], r["motion"], r["stop"] or r.get("unusable") or f'{r["result"]["score"]}', r["gains"])
    else:
        if a.real_hardware:
            gimbal, lens = hardware.connect(a.real_hardware, a.video, a.neutral), lens_file(a.folder)
        else:
            gimbal = sim.Sim_Gimbal(sim.Plant.random(a.seed), seed=a.seed)
            lens = gimbal.camera.lens
        session = tune.Session(gimbal, lens, store, safety.Limits(), unattended=a.unattended,
                               power=shlex.split(a.power_off), approved=approved(a.folder))
        gains = store.best() or STOCK
        if a.command == "run":
            result = session.run(experiments.ALL[a.name], gains)
            print({k: v for k, v in result.items() if k not in runner.ARRAYS})
        elif a.command == "shutter":
            path, _ = runner.run(gimbal, experiments.ALL["pan_fast"], gains, session.limits, lens, store, **session.options)
            lens.readout_s = runner.find_readout(lens, *store.load(path)[1:], gimbal.neutral)
            save_lens(a.folder, lens)
            print(f"{lens.readout_s * 1e3:.1f} ms from the first to the last row")
        elif a.command == "identify":
            session.identify(gains)
        else:
            extra = (experiments.MOVING_TRAIN, experiments.MOVING_HELD_BACK) if a.base else ({}, {})
            best, _ = session.tune(gains, {**experiments.TRAIN, **extra[0]}, {**experiments.HELD_BACK, **extra[1]}, a.blocks)
            print(best)


if __name__ == "__main__":
    try:
        main()
    except (runner.Refused, runner.Stopped, ValueError) as error:
        sys.exit(f"STOPPED: {error}")
