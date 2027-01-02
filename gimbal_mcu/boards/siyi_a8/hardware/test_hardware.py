#!/usr/bin/env python3
"""Tests of the hardware file, the thermal model and the bench settings that rest on them.

    test_hardware.py            all checks, then each one again on a broken version, where it must fail
    test_hardware.py mass       checks whose name contains the word
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest import mock

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402
from scipy.linalg import expm  # noqa: E402

import hardware  # noqa: E402
import heat3d  # noqa: E402
import identify  # noqa: E402
import identify_sim  # noqa: E402
import measure  # noqa: E402
import network  # noqa: E402
import sample  # noqa: E402

HERE = Path(__file__).resolve().parent
MCU = HERE.parents[2]
TOML = (HERE / "hardware.toml").read_text()
PROFILE = HERE.parent / "board_profile.cpp"


def expect(ok, text):
    if not ok:
        raise AssertionError(text)


def near(a, b, share, text):
    expect(abs(a - b) <= share * abs(b), f"{text}: {a:.5g}, expected {b:.5g}")


def from_text(text):
    with tempfile.NamedTemporaryFile("w", suffix=".toml") as f:
        f.write(text)
        f.flush()
        return hardware.Hardware(f.name)


def best():
    hw = from_text(TOML)
    return hw, network.Network(hw, hw.best())


# --- checks ---------------------------------------------------------------------------------------

def definition():
    hw = from_text(TOML)
    for bad in (TOML.replace("r_yaw_ohm = { value = 10", "r_yaw_ohm = { value = 99"), TOML.replace('kind = "guessed"', 'kind = "sure"', 1)):
        try:
            from_text(bad)
        except ValueError:
            continue
        raise AssertionError("a value outside its bounds or an unknown kind was accepted")
    for a in network.AXES:
        e = hw.entries[f"motor.r_{a}_ohm"]
        expect(e["kind"] == "guessed" or e["source"].startswith("bench "), "a motor value is not marked as a guess, but names no bench reading")
    for name, e in hw.entries.items():
        x = hardware.draw(e, np.linspace(0, 1, 101)[:-1])
        expect(e["low"] - 1e-9 * abs(e["low"]) <= x.min() and x.max() <= e["high"] + 1e-9 * abs(e["high"]), f"{name}: sample outside bounds")


def mass_and_size():
    hw = from_text(TOML)
    for ka in (0.25, 100):
        for kc in (0.25, 100):
            total = sum(hardware.node_masses_g(hw, k_arm=ka, k_camera=kc).values()) + hw.data["undrawn"]["mass_g"]["value"]
            near(total, hw["published.mass_g"], 0.18, "mass in g")
    for got, axis in zip(hardware.envelope_mm(hw), "xyz"):
        expect(abs(got - hw[f"published.size_{axis}_mm"]) <= 1, f"size {axis}: {got}")


def network_keeps_energy():
    _, net = best()
    volts, air = np.array([[1.0, 2.0, 5.0]]), 30.0
    t = net.steady(volts, air, sun=500.0, wind=3.0)
    one = np.ones(1)
    put = net.heat(t, volts, 500 * one, 0).sum()
    near((net.film(t, air * one, 3 * one) * net.area * (t - air)).sum(), put, 1e-3, "steady heat to the air in W")
    near(-np.triu(net.k[0], 1).sum() * 2, np.trace(net.k[0]), 1e-9, "heat leaving one part arrives in another")


def network_in_time():
    """Against the exact solution of the same linear network, and with a finer step."""
    hw, net = best()
    volts, air = np.array([[0, 0, 5.0]]), 25.0
    warm = net.steady([[0, 0, 0]], air)
    film, heat = net.film(warm, np.array([air]), np.zeros(1)), net.heat(warm, volts, np.zeros(1), 0)
    with mock.patch.object(network.Network, "film", lambda *a: film), mock.patch.object(network.Network, "heat", lambda *a: heat):
        def end(dt):
            return [t for _, t, _ in net.run(warm, volts, air, [60], first_dt=dt)][-1][0]
        k = net.k[0] + np.diag(film[0] * net.area[0])
        final = np.linalg.solve(k, heat[0] + film[0] * net.area[0] * air)
        exact = final + expm(-k / net.c[0][:, None] * 60) @ (warm[0] - final)
        rough, fine = end(0.25), end(0.0625)
    hot = network.ID["hot_pitch"]
    near(rough[hot] - warm[0, hot], exact[hot] - warm[0, hot], 0.01, "winding rise after 60 s")
    near(abs(fine[hot] - exact[hot]), abs(rough[hot] - exact[hot]) / 4, 0.3, "error falls with the step")


def motor_loss():
    hw, net = best()
    cold = np.full((1, len(network.NODES)), 25.0)
    volts = np.array([[0, 0, 5.0]])
    off = net.heat(cold, 0 * volts, np.zeros(1), 0)
    power = (net.heat(cold, volts, np.zeros(1), 0) - off).sum()
    near(power, 1.5 * 25 / (hw["motor.r_pitch_ohm"] + hw["driver.r_bridge_ohm"]), 1e-6, "three-phase loss in W")
    expect((net.heat(cold + 80, volts, np.zeros(1), 0) - off).sum() < 0.85 * power, "at a fixed voltage a hot winding takes less power")


def cubes_against_formulas():
    n, size, k, h, q = 20, 0.001, 2.0, 50.0, 1e6
    solid = np.zeros((n + 2, 3, 3), bool)
    solid[1:-1, 1, 1] = True
    grid = heat3d.Grid(solid, np.full(solid.shape, k), np.full(solid.shape, 2e6), np.where(solid, 0, -1), size)
    grid.faces[:] = 0
    grid.faces[[0, -1]] = 1  # a wall, cooled on both sides
    half = n * size / 2
    film = 1 / (1 / h + size / 2 / k)  # from the centre of the last cube
    matrix, loss = grid.matrix(np.full(n, film))
    t = heat3d.solve(matrix, np.full(n, q * size**3))
    near(t.max(), q * half / h + q * half**2 / (2 * k), 0.005, "middle of a heated wall")
    # slowest cosine of the same wall without heat: tan(x) x = h L / k
    x = np.linspace(1e-6, np.pi / 2 - 1e-6, 2000001)
    root = x[np.argmin(np.abs(x * np.tan(x) - h * half / k))]
    place = (np.arange(n) + 0.5) * size - half
    start = np.cos(root * place / half)
    rate = k / 2e6 * (root / half) ** 2
    for steps, share in ((50, 0.012), (400, 0.002)):
        end, error = heat3d.transient(grid, np.full(n, film), np.zeros(n), start, 0.0, 1 / rate / steps, steps)
        near(end[n // 2], start[n // 2] * np.exp(-1), share, f"cooling wall, {steps} steps")
        expect(error < 1e-6, "energy lost")


def network_against_cubes():
    for case in ("pitch 5 V, for ever", "pitch 5 V, for ever, plastic arms and camera"):
        rows, error = heat3d.compare(from_text(TOML), **heat3d.CASES[case])
        expect(error < 1e-6, f"energy error {error}")
        for part in ("winding_pitch", "stator_pitch", "bracket_pitch"):
            lump, cube, _ = rows[part]
            ratio = (cube - 25) / (lump - 25)
            expect(0.95 < ratio < 1.27, f"{case}: rise of {part} is {ratio:.2f} times the network's, beyond model.motor_rise_factor")


def simulator_settings():
    with tempfile.TemporaryDirectory() as d:
        (Path(d) / "plant.h").write_text(hardware.cpp(from_text(TOML)))
        (Path(d) / "t.cpp").write_text('#include "plant.h"\nint main(){auto c=hardware_plant_config();Sim::Gimbal_Plant p(c);return !(c.torque_nm_per_v[1]>0);}')
        done = subprocess.run(["g++", "-std=c++20", "-DGIMBAL_ALGORITHM_PID_VOLTAGE", f"-I{MCU}", f"{d}/t.cpp", *map(str, [MCU / "sim/gimbal_plant.cpp", *(MCU / "core").glob("*.cpp")]), "-x", "c", str(MCU / "axis_pid.c"), "-o", f"{d}/t"], capture_output=True, text=True)
        expect(done.returncode == 0, done.stderr[-600:])
        expect(subprocess.run([f"{d}/t"]).returncode == 0, "no torque")


ESTIMATOR = ["core/estimator.h", "core/estimator.cpp"]


def fusion_follows_heat(change=lambda s: s):
    with tempfile.TemporaryDirectory() as d:
        (Path(d) / "core").mkdir()
        for f in ESTIMATOR:
            (Path(d) / f).write_text(change((MCU / f).read_text()))
        cmd = ["g++", "-std=c++17", "-O2", f"-I{d}", f"-I{MCU}", f"-I{MCU}/core", str(HERE / "fusion.cpp"), f"{d}/core/estimator.cpp", str(MCU / "core/kinematics.cpp"), "-o", f"{d}/f"]
        done = subprocess.run(cmd, capture_output=True, text=True)
        expect(done.returncode == 0, done.stderr[-600:])

        def run(*a):
            return [float(x) for x in subprocess.run([f"{d}/f", *map(str, a)], capture_output=True, text=True, check=True).stdout.split()]
        tilt, _, heading, status = run(0, 0.01, 10, 120, 0.08, 0, 900)
        expect(tilt < 0.1 and status == 1, f"typical warm-up tilts the picture by {tilt} deg, status {status}")
        near(heading, 60 * 0.1, 0.15, "without a vehicle heading the picture turns with the bias, deg/min")
        tilt, _, _, status = run(0, 0.03, 18, 120, 0.08, 0, 900)
        expect(tilt < 0.5 and status == 1, f"bad warm-up tilts the picture by {tilt} deg")


def results():
    return json.loads((HERE / "results.json").read_text())


def results_are_current():
    """A small new draw must agree with results.json, or someone changed a value and not the results."""
    new = sample.stall(from_text(TOML), "bench", "pitch", 400, 5, volts=(5.0,))["volts"]["5.0"]["at"]
    old = results()["stall bench pitch"]["volts"]["5.0"]["at"]
    for time in ("10", "174"):
        for i, share in enumerate((0.08, 0.06, 0.15)):
            near(new[time]["winding_c"][i], old[time]["winding_c"][i], share, f"winding after {time} s. Run sample.py again")


def bench_settings(text=None):
    """The port's bench limits against the ranges."""
    text = text or PROFILE.read_text()
    share = float(re.search(r"REDUCED = FLIGHT \? [\d.]+f : ([\d.]+)f", text)[1])
    strained = int(re.search(r"STRAINED_US = FLIGHT \? \d+ : (\d+)", text)[1]) / 1e6
    data = results()
    for axis in network.AXES:
        volts = data[f"stall bench {axis}"]["volts"]
        safe = [float(v) for v, r in volts.items() if r["at"]["3600"]["over"] <= 0.005]
        expect(5 * share <= max(safe), f"{axis}: a held joint may push with {5 * share} V, safe for an hour up to {max(safe)} V")
        times = [int(s) for s, r in volts["5.0"]["at"].items() if r["over"] <= 0.02]
        expect(strained <= max(times, default=0), f"{axis}: full drive for {strained} s, in bounds for {max(times, default=0)} s")


def bench_readings():
    hw = from_text(TOML)
    truth = {n: v[:1] for n, v in hw.sample(1, seed=11).items()}
    held = dict(axis="pitch", volts=1.9, seconds=600, room_c=21)
    told = dict(measure.predict(hw, truth, [held]))
    r = float(truth["motor.r_pitch_ohm"][0])
    readings = {"date": "test", "identified": [dict(axis="pitch", resistance=r + hw["driver.r_bridge_ohm"], resistance_error=0.02 * r)],
                "held": [dict(held, motor_case_c=float(told["case"][0]), winding_warmed=float(told["winding"][0]), half_cooled_s=float(told["half"][0]))]}
    with contextlib.redirect_stdout(io.StringIO()) as said:
        measure.direct(hw, readings)
        measure.narrow(hw, readings, n=1500)
    e = hw.entries["motor.r_pitch_ohm"]
    expect(e["low"] <= r <= e["high"] and e["kind"] == "measured", f"true {r:.3g} ohm, file says {e['low']:.3g} to {e['high']:.3g}")
    a, b, c, d = map(float, re.search(r"air: (\d+) to (\d+) before these temperatures, (\d+) to (\d+)", said.getvalue()).groups())
    expect(d - c < 0.8 * (b - a), "the temperatures did not narrow the answer")
    with tempfile.TemporaryDirectory() as tmp:
        hw.path = Path(tmp) / "h.toml"
        hw.path.write_text(TOML)
        measure.write(hw, hardware.Hardware(HERE / "hardware.toml").entries)
        back = hardware.Hardware(hw.path)
        near(back["motor.r_pitch_ohm"], r, 0.01, "value written and read again")
        expect(len(hw.path.read_text().splitlines()) == len(TOML.splitlines()), "comments lost")
    wild = {"date": "test", "held": [dict(held, motor_case_c=400.0)]}
    try:
        measure.narrow(from_text(TOML), wild, n=500)
    except SystemExit:
        return
    raise AssertionError("an impossible temperature was accepted")


def motor_identified():
    """Simulated units with unknown everything. 40 s each at most, so only a few here: see identify.py --units."""
    hw = from_text(TOML)
    for seed in (300, 301, 302, 304):      # roll, pitch and yaw, with and without usable current inputs
        unit = identify_sim.Unit(hw, seed, identify.Meter(0.001), readings="dead" if seed == 304 else "good", rail_measured=True)
        out = identify.Result(unit.axis)
        identify.check_direction(unit, out)
        identify.resistance(unit, *unit.rail_reading(), out)
        value, error, _ = out.values["resistance"]
        expect(abs(value - unit.r_cold) < 2.5 * error and error < 0.12 * value, f"unit {seed}: {value:.2f} +- {error:.2f} ohm, really {unit.r_cold:.2f}")
        found = [out.channels[p][0] for p in "ABC"] if out.channels else None
        expect(found == (None if seed == 304 else list(unit.place)), f"unit {seed}: wrong current inputs {found}")


def motor_faults_stop(faults=("order", "reversed", "open", "one phase")):
    hw = from_text(TOML)
    words = {"order": "wrong way", "reversed": "pulls away", "open": "disconnected", "one phase": ""}
    for fault in faults:
        for seed in (1, 2, 3):
            unit = identify_sim.Unit(hw, seed, identify.Meter(0.001), fault=fault)
            try:
                identify.identify(unit, unit.axis)
            except identify.Stop as e:
                expect(words[fault] in str(e) or "wrong phase order" in str(e), f"{fault}: {e}")
                expect(getattr(unit, "stopped", False), f"{fault}: motors were left on")
                continue
            raise AssertionError(f"{fault}, unit {seed}: not noticed")


def motor_voltage_is_small():
    """No step may ask for more than 2 V or leave a small range of the joint."""
    hw, steps = from_text(TOML), []
    unit = identify_sim.Unit(hw, 301, identify.Meter(0.001), readings="good")
    run = unit.run
    def watch(step):
        r = run(step)
        steps.append((step, max(abs(step.volts), np.hypot(r.q_v, r.d_v).max()), np.abs(identify.joint_deg(r.count)).max()))
        return r
    unit.run = watch
    identify.identify(unit, unit.axis)
    worst = max(steps, key=lambda s: s[1])
    expect(worst[1] <= 2.0 + 1e-6, f"{worst[0]} uses {worst[1]:.2f} V")
    far = max(steps, key=lambda s: s[2])
    expect(far[2] < 45, f"{far[0]} moves the joint {far[2]:.0f} deg from neutral")


CHECKS = [motor_identified, motor_faults_stop, motor_voltage_is_small, definition, mass_and_size, network_keeps_energy, network_in_time, motor_loss, cubes_against_formulas,
          network_against_cubes, simulator_settings, fusion_follows_heat, results_are_current, bench_settings, bench_readings]


# --- broken versions ------------------------------------------------------------------------------

@contextlib.contextmanager
def toml(old, new):
    expect(old in TOML, f"nothing to break: {old}")
    with mock.patch.dict(globals(), TOML=TOML.replace(old, new)):
        yield


@contextlib.contextmanager
def after(cls, name, spoil):
    """Runs the real method, then spoils its work."""
    real = getattr(cls, name)

    def wrong(self, *a, **k):
        return spoil(self, real(self, *a, **k))
    with mock.patch.object(cls, name, wrong):
        yield


def one_way(net, _):
    net.k[:, network.ID["hot_pitch"], network.ID["stator_pitch"]] *= 0.5


def light(net, _):
    net.c *= 0.7


def no_joint(grid, _):
    i, j, g = grid.links
    grid.links = (i, j, g / 2)


def loss_times_two(net, q):
    return 2 * q


BROKEN = {
    motor_identified: lambda: mock.patch.object(identify, "ASSUMED_RAIL_V", 8.0),
    motor_faults_stop: lambda: mock.patch.object(identify, "check_direction", lambda machine, out: None),
    motor_voltage_is_small: lambda: mock.patch.object(identify, "LEVELS", (3.0, -3.0)),
    definition: lambda: mock.patch.object(hardware, "KINDS", {"measured", "published", "derived", "guessed", "sure"}),
    mass_and_size: lambda: toml("rho = 7600", "rho = 23000"),
    network_keeps_energy: lambda: after(network.Network, "__init__", one_way),
    network_in_time: lambda: mock.patch.object(network.Network, "step", lambda self, t, dt, *a, _real=network.Network.step, **k: _real(self, t, dt * (1.3 if dt < 1e6 else 1), *a, **k)),
    motor_loss: lambda: after(network.Network, "heat", loss_times_two),
    cubes_against_formulas: lambda: after(heat3d.Grid, "__init__", no_joint),
    network_against_cubes: lambda: mock.patch.object(network.Network, "spread", staticmethod(lambda link, v: 5.0 + 0 * v["motor.g_mount_w_k"])),
    simulator_settings: lambda: mock.patch.object(hardware, "cpp", lambda hw, _real=hardware.cpp: _real(hw).replace("torque_nm_per_v", "torque")),
    fusion_follows_heat: contextlib.nullcontext,
    results_are_current: lambda: toml("r_pitch_ohm = { value = 10, low = 3", "r_pitch_ohm = { value = 6, low = 2"),
    bench_settings: contextlib.nullcontext,
    bench_readings: lambda: mock.patch.object(measure, "direct", lambda hw, r, _real=measure.direct: _real(hw, {**r, "identified": [dict(w, resistance=1.5 * w["resistance"]) for w in r["identified"]]})),
}
ARGUMENTS = {  # broken source text instead of a broken module
    fusion_follows_heat: lambda: (lambda s: s.replace("BIAS_LIMIT_RADS = 0.06108652f", "BIAS_LIMIT_RADS = 0.0f"),),
    bench_settings: lambda: (re.sub(r"(STRAINED_US = FLIGHT \? \d+ : )\d+", r"\g<1>174000000", PROFILE.read_text()),),
}


def main():
    want, failed = sys.argv[1] if len(sys.argv) > 1 else "", 0
    for check in CHECKS:
        if want not in check.__name__:
            continue
        try:
            check()
            word = "pass"
        except AssertionError as e:
            word, failed = f"FAIL: {e}", failed + 1
        try:
            with BROKEN[check]():
                check(*(ARGUMENTS[check]() if check in ARGUMENTS else ()))
            broken, failed = "NOT NOTICED", failed + 1
        except AssertionError as e:
            broken = f"noticed ({str(e)[:90]})"
        print(f"{check.__name__}: {word}. Broken version: {broken}", flush=True)
    sys.exit(bool(failed))


if __name__ == "__main__":
    main()
