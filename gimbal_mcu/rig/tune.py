"""Identify, choose, search, and a last check on motions that were held back."""
from dataclasses import dataclass, replace
import math

import numpy as np
from scipy import signal, stats
from scipy.optimize import least_squares

from . import experiments, measure, runner, safety
from .gains import ORDER, Model, choose, refusal

WORTH = 0.02                        # a gain below 2 % is not worth a change
WORSE = 0.10                        # no single motion may lose more than this


def identify(axis, record, t0_index):
    """Response from motor voltage to joint rate, from a run with a sweep on this axis.

    The added signal is the reference: its correlation with rate over that with voltage is the plant
    alone, although the loop is closed. Dry friction takes a voltage of its own, against the motion. It is
    fitted too, or it would look like more delay.
    """
    rate = measure.gyro_rads(record)[:, {"roll": 1, "pitch": 0, "yaw": 2}[axis]]
    volts = record["demand_mv"][:, ORDER.index(axis)] / 1000 * (1 if axis == "roll" else -1)
    added = record["added_mv"] / 1000
    use = slice(t0_index, None)
    settings = dict(fs=1000, nperseg=1024, noverlap=768, detrend="linear")
    f, with_rate = signal.csd(added[use], rate[use], **settings)
    _, with_volts = signal.csd(added[use], volts[use], **settings)
    _, sure = signal.coherence(added[use], rate[use], **settings)
    _, with_drag = signal.csd(added[use], np.tanh(rate[use] / 0.02), **settings)
    band = (f >= 15) & (f <= 75) & (sure > 0.5)
    if band.sum() < 20:
        raise ValueError(f"{axis}: the sweep does not show in the motion")
    f, with_rate, with_volts, with_drag = f[band], with_rate[band], with_volts[band], with_drag[band]
    weight = np.sqrt(sure[band] / (1.05 - sure[band]))
    weight /= weight.max()
    s = 2j * np.pi * f

    def misfit(x):
        model = np.exp(x[0] - s * x[2] * 1e-3) / (s + np.exp(x[1]))
        off = np.log(with_rate / (with_volts - x[3] * with_drag) / model)
        off = off.real + 1j * ((off.imag + np.pi) % (2 * np.pi) - np.pi)
        return np.r_[off.real * weight, off.imag * weight]
    fit = least_squares(misfit, [5.0, 1.0, 1.0, 0.05], loss="soft_l1", f_scale=0.1,
                        bounds=([0, -5, 0, 0], [10, 6, 20, 0.5]))
    spread = np.sqrt(np.diag(np.linalg.pinv(fit.jac.T @ fit.jac)) * 2 * fit.cost / (len(fit.fun) - 4))
    response = float(np.exp(fit.x[0]))
    if np.sqrt(2 * fit.cost / len(fit.fun)) > 0.35 or spread[0] > 0.1:
        raise ValueError(f"{axis}: one stiff joint does not explain this response. Do not tune from it")
    # Overlapping windows are not independent, which 4 makes up for, and 8 % is the least: dry friction
    # hides up to 7 % of the response on the simulated gimbals.
    return Model(response, response * max(0.08, 4 * 1.96 * float(spread[0])), float(np.exp(fit.x[1])), float(fit.x[2] * 1e-3))


@dataclass
class Verdict:
    better: bool
    change: float                   # of the error, as a share. -0.1 is 10 % less error
    low: float
    high: float
    why: str


def judge(rows, tests=1):
    """rows: {motion: [(a1, b1, b2, a2), ...]}, scores of runs made in that order.

    Each block of four cancels a steady drift. The interval is wide enough for the number of
    candidates that are tried, or luck would pass one of them sooner or later.
    """
    blocks = {name: [math.log(b1 * b2 / (a1 * a2)) / 2 for a1, b1, b2, a2 in quads] for name, quads in rows.items()}
    # Motions differ in how much they gain, and that is not noise: take each motion's own mean off.
    n = sum(map(len, blocks.values()))
    free = n - len(blocks)
    if free < 3:
        raise ValueError("too few blocks to judge")
    left = sum((x - np.mean(v)) ** 2 for v in blocks.values() for x in v)
    means = {name: float(np.mean(v)) for name, v in blocks.items()}
    mean = float(np.mean(list(means.values())))
    error = math.sqrt(left / free * sum(1 / len(v) for v in blocks.values())) / len(blocks)
    half = float(stats.t.ppf(1 - 0.025 / tests, free)) * error
    worst = max(means, key=means.get)
    change, low, high = (math.exp(x) - 1 for x in (mean, mean - half, mean + half))
    if high >= 0:
        why = "not proven"
    elif change > -WORTH:
        why = "too small to matter"
    elif means[worst] > math.log(1 + WORSE):
        why = f"{worst} got worse"
    else:
        return Verdict(True, change, low, high, "better")
    return Verdict(False, change, low, high, why)


class Session:
    """One gimbal on the bench, one lens and one folder of results."""

    def __init__(self, gimbal, lens, store, limits, log=print, **options):
        self.gimbal, self.lens, self.store, self.limits, self.log = gimbal, lens, store, limits, log
        self.options, self.models = options, None

    def run(self, motion, gains, label=""):
        for _ in range(2):          # a run without a usable picture may be made once more
            path, result = runner.run(self.gimbal, motion, gains, self.limits, self.lens, self.store,
                                      conditions=dict(label=label), **self.options)
            if result:
                return result
        raise ValueError(f"two unusable runs of {motion.name}, see {path}.json")

    def identify(self, gains):
        models = {}
        for axis in ORDER:
            # A loose gimbal shakes more. A small sweep first tells how large the real one may be.
            rate = self.run(experiments.SWEEP[axis], gains, "probe")["record"]["gyro"][int(experiments.START * 1000):] / 65.536
            most = max(safety.shake(rate[i:i + 250]) for i in range(0, len(rate) - 250, 125))
            volts = min(1.2, 0.4 * 0.6 * self.limits.shake_dps * safety.SWEEP_SHAKE / most)
            result = self.run(experiments.sweep(axis, round(volts, 2)), gains, "identify")
            models[axis] = identify(axis, result["record"], int(experiments.START * 1000))
            self.log(f"{axis}: {models[axis].response:.0f} +- {models[axis].half_width:.0f} rad/s^2 per V, "
                     f"delay {models[axis].delay_s * 1e3:.2f} ms")
        self.models = models
        return models

    def compare(self, old, new, motions, blocks=2, tests=1):
        rows = {name: [] for name in motions}
        for _ in range(blocks):
            for name, motion in motions.items():
                rows[name].append(tuple(self.run(motion, g, label)["score"]
                                        for g, label in ((old, "A"), (new, "B"), (new, "B"), (old, "A"))))
        return judge(rows, tests)

    def try_change(self, old, new, motions, why, blocks=2, tests=1):
        """The better of the two. New gains that come too near to instability are never run."""
        reason = refusal(new, self.models)
        if reason:
            self.log(f"{why}: refused, {reason}")
            return old
        verdict = self.compare(old, new, motions, blocks, tests)
        self.log(f"{why}: {verdict.change:+.1%} ({verdict.low:+.1%} to {verdict.high:+.1%}), {verdict.why}")
        if verdict.better:
            self.store.keep(new, f"{why}: {verdict.change:+.1%}")
            return new
        return old

    def tune(self, start, motions=None, held_back=None, blocks=2, search=True):
        """Returns (gains, verdict of the last check). Falls back to start when that check fails."""
        motions, held_back = motions or experiments.TRAIN, held_back or experiments.HELD_BACK
        if self.store.best() is None:
            self.store.keep(start, "start")
        self.identify(start)
        changes = candidates() if search else []
        tests = len(changes) + 1
        best = self.try_change(start, choose(self.models), motions, "from the model", blocks, tests)
        for name, change in changes:
            best = self.try_change(best, change(best), motions, name, blocks, tests)
        if best == start:
            return start, None
        verdict = self.compare(start, best, held_back, blocks)
        self.log(f"last check: {verdict.change:+.1%} ({verdict.low:+.1%} to {verdict.high:+.1%}), {verdict.why}")
        if not verdict.better:
            self.store.keep(start, "the last check failed")
            return start, verdict
        return best, verdict


def candidates():
    """One change at a time, each from whatever is best by then."""
    rows = [("angle gain +20 %", lambda g: replace(g, angle=g.angle * 1.2))]
    for axis in ORDER:
        rows.append((f"{axis} +20 %", lambda g, axis=axis: g.scaled(axis, 1.2)))
    return rows
