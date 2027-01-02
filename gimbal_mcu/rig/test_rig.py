"""The whole tuning loop against simulated gimbals. mutants.py shows that these tests can fail.

    python3 -m unittest gimbal_mcu.rig.test_rig            about 4 minutes on one core
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from gimbal_mcu.rig import camera_sim, experiments, gains, hardware, measure, runner, safety, sim, stream, tune

ROOT = Path(__file__).resolve().parents[2]
LIMITS = safety.Limits()
SCRATCH = tempfile.TemporaryDirectory(prefix="rig-test-")


def degrees_off(a, b):
    return np.degrees(Rot.from_matrix(np.swapaxes(a, -1, -2) @ b).as_rotvec())


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def make(seed=0, **options):
    gimbal = sim.Sim_Gimbal(sim.Plant.random(seed) if seed else sim.Plant(), seed=seed, **options)
    return gimbal, runner.Store(tempfile.mkdtemp(dir=SCRATCH.name))


def one(gimbal, store, motion, g=gains.STOCK, limits=LIMITS, **options):
    return runner.run(gimbal, motion, g, limits, gimbal.camera.lens, store, **options)[1]


def truth_for(gimbal, result):
    t, camera, base = gimbal.truth_motion()
    k = np.clip(np.round(result["fused"].t * 1000).astype(int) - 1, 0, len(t) - 1)
    return measure.level(measure.Motion(result["fused"].t, camera[k], base[k], 0, 0), result["record"])


class Measurement(unittest.TestCase):
    def setUp(self):
        self.camera = camera_sim.Camera(3)
        self.t = np.arange(0, 2, 0.001)

    def turning(self, amplitude):
        """Yaw and pitch at once, and the turn rate in lens axes."""
        angle = np.c_[amplitude * np.sin(2 * np.pi * .6 * self.t), 0 * self.t, amplitude / 2 * np.sin(2 * np.pi * .5 * self.t)]
        turns = Rot.from_euler("ZYX", angle, degrees=True).as_matrix()
        step = Rot.from_matrix(np.einsum("nji,njk->nik", turns[:-1], turns[1:])).as_rotvec() * 1000
        def index(x):
            return np.clip(np.round(np.atleast_1d(x) * 1000).astype(int), 0, len(step) - 1)
        mount = self.camera.skew @ measure.LENS_TO_GIMBAL
        return (lambda x: turns[index(x)]), (lambda x: mount.T @ step[index(x)[0]])

    def error(self, lens, amplitude, when, corners=None, still=False):
        turning, rate = self.turning(amplitude)
        corners = corners or self.camera.corners(turning, when)
        found = measure.pose(corners, lens, (0, 0, 0) if still else rate(when))
        return np.full(3, 99.0) if found is None else degrees_off(self.camera.view(turning(when))[0][0].T, found.rotation)

    def test_drawn_images_through_a_measured_lens(self):
        true = self.camera.lens
        lens = measure.calibrate(self.camera.calibration_views(30), true.size)
        self.assertLess(abs(lens.matrix[0, 0] / true.matrix[0, 0] - 1), 0.001)
        lens.readout_s = true.readout_s
        turning, _ = self.turning(12)                   # up to 45 deg/s, 3 pixels of blur
        off = [self.error(lens, 12, when, measure.find_corners(self.camera.draw(turning, when))) for when in (.1, .4, .9, 1.3)]
        self.assertLess(rms(off), 0.04)
        plain = measure.Lens(lens.size, lens.matrix, np.zeros(5), lens.readout_s)
        self.assertGreater(rms(self.error(plain, 12, .4)), 0.1, "the lens distortion matters here")

    def test_part_of_a_board_is_enough_and_less_is_refused(self):
        image = self.camera.draw(self.turning(0)[0], 0.5)
        part = image.copy()
        part[:, 1000:] = 90
        self.assertLess(rms(self.error(self.camera.lens, 0, 0.5, measure.find_corners(part))), 0.08)
        part[:, 640:] = 90
        self.assertIsNone(measure.find_corners(part))
        ids = np.arange(13)
        self.assertIsNone(measure.usable(measure.Corners(ids, np.zeros((13, 2)))), "one row leaves the tilt open")

    def test_rolling_shutter_is_undone_and_its_time_is_found(self):
        lens, times = self.camera.lens, np.arange(.05, 1.9, .1)
        fixed = rms([self.error(lens, 15, w) for w in times])
        ignored = rms([self.error(lens, 15, w, still=True) for w in times])
        self.assertLess(fixed, 0.06)
        self.assertGreater(ignored, 3 * fixed)
        turning, rate = self.turning(15)
        found = measure.fit_readout([self.camera.corners(turning, w) for w in times], lens, [rate(w) for w in times])
        self.assertAlmostEqual(found, lens.readout_s, delta=0.002)

    def test_the_readout_time_comes_from_one_fast_run(self):
        gimbal, store = make(2)
        path, _ = runner.run(gimbal, experiments.ALL["pan_fast"], gains.STOCK, LIMITS, gimbal.camera.lens, store)
        unknown = measure.Lens(gimbal.camera.lens.size, gimbal.camera.lens.matrix, gimbal.camera.lens.distortion)
        found = runner.find_readout(unknown, *store.load(path)[1:], gimbal.neutral)
        self.assertAlmostEqual(found, gimbal.camera.lens.readout_s, delta=0.002)

    def test_motion_is_right_to_hundredths_of_a_degree(self):
        gimbal, store = make(2)
        gimbal.camera.skew = Rot.from_rotvec(np.radians([1.5, -1.0, 1.0])).as_matrix()      # a crooked lens
        for name, limit in (("pan_fast", 0.03), ("base", 0.01)):
            result = one(gimbal, store, experiments.ALL[name])
            true, use = truth_for(gimbal, result), slice(7500, None)
            self.assertLess(rms(degrees_off(true.camera[use], result["fused"].camera[use])), limit)
            self.assertLess(rms(degrees_off(true.base[use], result["fused"].base[use])), 0.08)    # encoder steps: 0.09
            self.assertAlmostEqual(result["offset_s"], gimbal.camera.offset_s, delta=0.004)

    def test_time_stamps_that_wait_for_the_network_are_noticed(self):
        gimbal, store = make(2)
        path, good = runner.run(gimbal, experiments.ALL["knock"], gains.STOCK, LIMITS, gimbal.camera.lens, store)
        t, camera, _ = gimbal.truth_motion()
        late_t, corners = gimbal.camera.film(t, camera, arrival=True)
        raw = store.load(path)[1]
        late = runner.analyse(experiments.ALL["knock"], gimbal.camera.lens, raw, late_t, corners, gimbal.neutral)
        self.assertLess(good["jitter_s"], 0.002)
        self.assertGreater(late["jitter_s"], 0.006)
        self.assertLess(abs(late["score"] / good["score"] - 1), 0.05, "the gyro carries the fast part")

    def test_no_wiggle_no_answer(self):
        gimbal, store = make(2)
        one(gimbal, store, experiments.ALL["hold"])
        _, raw, frame_t, corners = store.load(next((store.folder / "runs").glob("*.json")).with_suffix(""))
        reader = stream.Reader()
        reader.feed(raw)
        t, record, _ = reader.arrays()
        late, seen = t > 8, [(f, c) for f, c in zip(frame_t, corners) if f > 8 and c]
        poses = [measure.pose(c, gimbal.camera.lens) for _, c in seen]
        with self.assertRaises(ValueError):
            measure.align(np.array([f for f, _ in seen]), poses, t[late], measure.gyro_rads(record[late]))


class Telemetry(unittest.TestCase):
    def setUp(self):
        gimbal, _ = make()
        gimbal.start(gains.STOCK, LIMITS, {})
        self.raw = gimbal.exchange(sim.Drive(), 100)
        gimbal.close()

    def test_layout_and_rate(self):
        reader = stream.Reader()
        for i in range(0, len(self.raw), 7):            # in crumbs, as USB may deliver it
            reader.feed(self.raw[i:i + 7])
        t, record, headers = reader.arrays()
        self.assertEqual((len(t), len(headers), reader.lost), (100, 20, 0))
        np.testing.assert_allclose(np.diff(t), 0.001)
        self.assertEqual(headers[0]["gains_id"], stream.gains_id(gains.STOCK.values()))
        np.testing.assert_allclose(record["accel"][:, 1].mean() / 4096, 1, atol=0.01)     # gravity
        self.assertEqual(len(self.raw) * 10, 40800)

    def test_damage_and_loss(self):
        size = len(self.raw) // 20
        reader = stream.Reader()
        reader.feed(b"\xaa\x00" + self.raw[:size * 3] + self.raw[size * 4:size * 7] + b"junk" + self.raw[size * 7:])
        t, record, headers = reader.arrays()
        self.assertEqual((len(headers), reader.lost), (19, 1))
        even, filled = stream.fill_gaps(t, record)
        self.assertEqual((len(even), len(filled)), (100, 100))


class Safety(unittest.TestCase):
    # fault, rule on the computer, rule in the gimbal
    CASES = (("supply low", "supply", "supply"), ("supply high", "supply", "supply"),
             ("overcurrent", "current", "current"), ("hot", "temperature", "temperature"), ("joint", "joint", "joint"),
             ("throw", "rate", "rate"), ("heating", "heat rising", None), ("current creep", "current rising", None),
             ("oscillation", "shaking", None), ("telemetry", "telemetry lost", None), ("video", "video lost", None),
             ("wrong gains", "gains", None), ("cable", "telemetry lost", "silence"), ("not a number", None, "not a number"))
    EVERY = {"supply", "volts", "temperature", "heat rising", "rate", "joint", "run time", "state", "current",
             "current rising", "shaking", "telemetry lost", "video lost", "gains"}

    def stopped_by(self, kind, computer, in_gimbal):
        """Why the run ended, and the gimbal's own reason. computer: the rules that stay on."""
        gimbal, store = make(fault=sim.Faults(kind, 0.0 if kind == "wrong gains" else 8.0, no_gimbal_guard=not in_gimbal))
        skip = self.EVERY - set(computer)
        if not in_gimbal:
            skip |= {f"gimbal: {name}" for name in safety.GIMBAL_STOPS}
        try:
            one(gimbal, store, experiments.ALL["hold"], skip=skip)
        except runner.Stopped as stop:
            self.assertEqual(store.history()[-1]["stop"], str(stop), "a stopped run is saved too")
            return str(stop), gimbal
        return None, gimbal

    def test_each_rule_of_the_computer_alone(self):
        for kind, rule, _ in self.CASES:
            if rule:
                with self.subTest(kind):
                    self.assertEqual(self.stopped_by(kind, {rule}, False)[0], rule)
                    self.assertIsNone(self.stopped_by(kind, set(), False)[0], "without the rule nothing stops it")

    def test_each_rule_of_the_gimbal_alone(self):
        for kind, _, rule in self.CASES:
            if rule:
                with self.subTest(kind):
                    _, gimbal = self.stopped_by(kind, set(), True)
                    self.assertEqual(safety.GIMBAL_STOPS[gimbal.gimbal_stop], rule)

    def test_silence_and_run_time_in_the_gimbal(self):
        for limits, heard, reason in ((LIMITS, False, "silence"), (safety.Limits(run_s=0.5), True, "run time")):
            gimbal, _ = make()
            gimbal.start(gains.STOCK, limits, {})
            self.assertTrue(gimbal.motors_on())
            states = []
            for _ in range(40):
                gimbal.exchange(sim.Drive(), 20, heard)
                states.append(gimbal.motors_on())
            self.assertEqual(safety.GIMBAL_STOPS[gimbal.gimbal_stop], reason)
            self.assertEqual(sum(states), 12 if reason == "silence" else 25)      # 0.25 s and 0.5 s
            gimbal.close()

    def test_run_time_on_the_computer(self):
        guard = safety.Guard(safety.Limits(run_s=1), 0, sim.NEUTRAL)
        self.assertIsNone(guard.check(0, 0))
        guard.heard = 3.1
        self.assertEqual(guard.check(3.1, 0), "run time")

    def test_an_error_in_the_program_turns_the_motors_off(self):
        gimbal, store = make()
        calls = []
        real = gimbal.exchange
        def broken(drive, ms, heard=True):
            if gimbal.ms > 2000 and ms > 1:
                raise KeyboardInterrupt
            return real(drive, ms, heard)
        gimbal.exchange = broken
        gimbal.motors_off = lambda: calls.append("off") or b""
        with self.assertRaises(KeyboardInterrupt):
            one(gimbal, store, experiments.ALL["hold"])
        self.assertEqual(calls, ["off"])

    def test_the_power_is_cut_when_the_program_dies(self):
        with tempfile.TemporaryDirectory() as folder:
            for how in ("kill", "hang", "finish"):
                mark = Path(folder) / how
                code = textwrap.dedent(f"""
                    import sys, time
                    from gimbal_mcu.rig.safety import Dead_Man
                    man = Dead_Man(["touch", {str(mark)!r}], 0.5)
                    man.alive(); print("up", flush=True)
                    if {how!r} == "finish": man.finish()
                    time.sleep(3)""")
                child = subprocess.Popen([sys.executable, "-c", code], cwd=ROOT, stdout=subprocess.PIPE)
                child.stdout.readline()
                if how == "kill":
                    child.send_signal(signal.SIGKILL)
                time.sleep(1.5)
                self.assertEqual(mark.exists(), how != "finish", how)
                child.kill(), child.wait(), child.stdout.close()


class Tuning(unittest.TestCase):
    def test_the_measured_axis_is_the_true_one(self):
        for seed in (1, 2):                 # with a springy and with a stiff arm
            gimbal, store = make(seed)
            session = tune.Session(gimbal, gimbal.camera.lens, store, LIMITS, log=lambda text: None)
            models = session.identify(gains.STOCK)
            for axis, true in zip(gains.ORDER, gimbal.plant.response()):
                self.assertAlmostEqual(models[axis].response() / true, 1, delta=0.15, msg=axis)
                hz, _, imaginary = models[axis].points.T
                self.assertTrue((imaginary[(hz > 15) & (hz < 60)] < 0).all(), "speed follows the push later. Friction hides it below")
            hz, real, imaginary = models["yaw"].points.T
            inertia = np.hypot(real, imaginary) * hz
            high = (hz > 150) & (hz < 700)
            self.assertEqual(inertia[high].max() > 3 * np.median(inertia[hz < 60]), bool(gimbal.plant.arm_hz))
            if gimbal.plant.arm_hz:
                self.assertAlmostEqual(hz[high][inertia[high].argmax()] / gimbal.plant.arm_hz, 1, delta=0.05)

    def test_gains_that_come_near_to_instability_are_refused(self):
        models = {axis: gains.plain_axis(100, 0.0008) for axis in gains.ORDER}
        self.assertIsNone(gains.refusal(gains.STOCK, models))
        self.assertEqual(gains.choose(models), gains.STOCK)
        self.assertIn("yaw too close", gains.refusal(gains.STOCK.scaled("yaw", 2.5), models))
        self.assertIn("limits", gains.refusal(gains.STOCK.scaled("roll", 5), None))
        self.assertIn("number", gains.refusal(gains.STOCK.scaled("roll", float("nan")), None))
        strong = {axis: gains.plain_axis(450, 0.0008) for axis in gains.ORDER}
        self.assertIsNotNone(gains.refusal(gains.STOCK, strong))
        self.assertIsNone(gains.refusal(gains.choose(strong), strong))

    def test_a_badly_tuned_gimbal_gets_its_known_gains_back(self):
        gimbal, store = make(2)
        lines = []
        session = tune.Session(gimbal, gimbal.camera.lens, store, LIMITS, log=lines.append)
        bad = gains.STOCK
        for axis, factor in zip(gains.ORDER, (0.3, 0.35, 0.3)):
            bad = bad.scaled(axis, factor)
        motions = {k: experiments.TRAIN[k] for k in ("knock", "pan_slow")}
        best, last = session.tune(bad, motions, blocks=3, search=False)
        self.assertTrue(last.better, lines)
        self.assertLess(last.high, -0.2)
        self.assertEqual(best, gains.STOCK, "stock's gains are safe on this plant")
        self.assertEqual(store.best(), best)
        self.assertEqual(store.revert(), bad)
        # The same gains under two names must not look like progress.
        same = session.compare(best, best, motions, blocks=3)
        self.assertFalse(same.better, same)

    def test_luck_does_not_pass(self):
        """Noise alone, with a drift, for eight candidates in a row: at most 5 % of sessions are fooled."""
        random, fooled, found = np.random.default_rng(5), 0, 0
        def rows(gain, noise=0.1):
            out = {}
            for name in "abcd":
                drift = random.normal(0, 0.05)
                out[name] = [tuple(np.exp(random.normal(0, noise) + drift * k + (gain if k in (1, 2) else 0))
                                   for k in range(4)) for _ in range(3)]
            return out
        for _ in range(400):
            fooled += any(tune.judge(rows(0), 8).better for _ in range(8))
            found += tune.judge(rows(-0.25), 8).better
        self.assertLess(fooled, 0.05 * 400)
        self.assertGreater(found, 0.9 * 400)

    def test_one_motion_may_not_pay_for_the_others(self):
        def quads(change):
            return [(1, change * k, change, 1) for k in (0.99, 1.0, 1.01)]
        self.assertTrue(tune.judge({"a": quads(0.5), "b": quads(0.9)}).better)
        self.assertIn("b got worse", tune.judge({"a": quads(0.5), "b": quads(1.2)}).why)
        self.assertIn("too small", tune.judge({"a": quads(0.985), "b": quads(0.985)}).why)

    def test_a_failed_last_check_goes_back(self):
        gimbal, store = make(1)
        session = tune.Session(gimbal, gimbal.camera.lens, store, LIMITS, log=lambda text: None)
        session.identify = lambda g: setattr(session, "models", {a: gains.plain_axis(450, .0008) for a in gains.ORDER})
        answers = iter((tune.Verdict(True, -.2, -.3, -.1, "better"), tune.Verdict(False, .1, 0, .2, "not proven")))
        asked = []
        session.compare = lambda a, b, motions, *_: asked.append(set(motions)) or next(answers)
        best, _ = session.tune(gains.STOCK, search=False)
        self.assertEqual((best, store.best()), (gains.STOCK, gains.STOCK))
        self.assertFalse(asked[0] & asked[1], "the last check uses other motions")


class Records(unittest.TestCase):
    def test_a_run_can_be_repeated_from_its_file(self):
        gimbal, store = make(2)
        path, result = runner.run(gimbal, experiments.ALL["knock"], gains.STOCK, LIMITS, gimbal.camera.lens, store)
        info, *data = store.load(path)
        again = runner.analyse(experiments.ALL[info["motion"]], gimbal.camera.lens, *data, info["neutral"])
        self.assertEqual(again["score"], result["score"])
        self.assertEqual(gains.Gains.of(info["gains"]), gains.STOCK)
        for key in ("firmware", "source", "limits", "lens", "when"):
            self.assertTrue(info[key], key)

    def test_what_may_run_on_real_hardware(self):
        class Real:
            simulated, firmware = False, "abc"
        def asked(motion="hold", unattended=False, power=("off",), runs=(), approved=("abc",)):
            try:
                runner.permit(Real, experiments.ALL[motion], unattended, power, runs, approved)
            except runner.Refused as why:
                return str(why)
        good = [dict(firmware="abc", simulated=False, stop=None)] * 20
        self.assertIsNone(asked())
        self.assertIn("simulation tests", asked(approved=()))
        self.assertIsNone(asked(unattended=True, runs=good))
        self.assertIn("20 clean", asked(unattended=True, runs=good[1:]))
        self.assertIn("20 clean", asked(unattended=True, runs=[{**r, "simulated": True} for r in good]))
        self.assertIn("power switch", asked(unattended=True, runs=good, power=None))
        self.assertIn("never", asked("sweep_yaw", unattended=True, runs=good))
        self.assertIn("never", asked("base", unattended=True, runs=good))
        stopped = dict(firmware="abc", simulated=False, stop="rate")
        self.assertIn("last run stopped", asked(runs=good + [stopped]))
        self.assertIsNone(asked(runs=good + [{**stopped, "cleared": True}]))


class Wire:
    """The gimbal's end of the cable: understands the real requests and runs the simulation."""

    def __init__(self, gimbal, old=False):
        self.gimbal, self.old, self.out, self.time, self.drive, self.sent = gimbal, old, b"", 100.0, sim.Drive(), []

    def clock(self):
        return self.time

    def reply(self, command, payload):
        return bytes([0xAA, 2, 2, len(payload), 0x55, 0, 0, 0x2E, 0xD0, 0xF0, command]) + payload + b"\x66"

    def write(self, data):
        command, payload = data[10], data[11:-1]
        self.sent.append(command)
        if self.old:
            return
        if command == hardware.START:
            values = gains.Gains.of(np.frombuffer(payload[:76], "<f4"))
            limits = sim.Bench_Limits.from_buffer_copy(payload[76:])
            assert abs(limits.run_ms - LIMITS.run_s * 1000) < 1 and abs(limits.current - LIMITS.current) < 1e-6
            self.gimbal.start(values, LIMITS, {})
            self.out += self.reply(command, stream.gains_id(values.values()).to_bytes(4, "little") + b"\0")
        elif command == hardware.DRIVE:
            self.drive = sim.Drive.from_buffer_copy(payload)
        elif command == hardware.STOP:
            self.gimbal.motors_off()
            self.out += self.reply(command, b"\0")

    def read(self, timeout):
        ms = max(1, round(timeout * 1000))
        self.time += ms / 1000
        if self.gimbal.session:
            self.out += self.gimbal.exchange(self.drive, ms)
        out, self.out = self.out, b""
        return out


class Camera_End:
    def __init__(self, gimbal, wire):
        self.gimbal, self.wire = gimbal, wire
        self.asked = 0

    @property
    def last(self):
        return self.wire.time

    def take(self):
        self.asked += 1
        return self.gimbal.video() if self.asked > 1 else None


class Real_Side(unittest.TestCase):
    def test_nothing_opens_without_the_words(self):
        for words in ("", "yes", "i am present"):
            with self.assertRaises(runner.Refused):
                hardware.connect(words, "", sim.NEUTRAL)
        self.assertNotIn("a8_usb_serial", sys.modules)

    def test_a_run_over_the_real_messages(self):
        inner, store = make(2)
        wire = Wire(inner)
        real = hardware.Gimbal(wire, Camera_End(inner, wire), "abc", sim.NEUTRAL, wire.clock)
        result = one(real_with_lens(real, inner), store, experiments.ALL["knock"], approved=("abc",))
        direct = one(make(2)[0], store, experiments.ALL["knock"])
        self.assertAlmostEqual(result["score"] / direct["score"], 1, delta=0.1)
        self.assertEqual((wire.sent[0], wire.sent[-1]), (hardware.START, hardware.STOP))

    def test_firmware_without_the_requests_is_refused(self):
        inner, store = make(2)
        wire = Wire(inner, old=True)
        real = hardware.Gimbal(wire, Camera_End(inner, wire), "abc", sim.NEUTRAL, wire.clock)
        with self.assertRaisesRegex(runner.Stopped, "CUT THE POWER"):
            one(real_with_lens(real, inner), store, experiments.ALL["hold"], approved=("abc",))
        self.assertNotIn(hardware.DRIVE, wire.sent)


def real_with_lens(real, inner):
    """one() takes the lens from .camera."""
    camera = real.camera
    camera.lens = inner.camera.lens
    return real


if __name__ == "__main__":
    unittest.main()
