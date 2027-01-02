"""One simulated motor in a simulated unit, for identify.py. Values are drawn from hardware.toml.

What the procedure must cope with: rail and converter efficiency off their nominal values, electronics whose load drifts and
flickers, a display that rounds, current inputs in unknown order and scale, imbalance, friction, cogging,
an encoder that is not straight, and copper that warms while it is measured.
"""
import math

import numpy as np

from identify import AXES, PAIRS, Meter, Record

DT = 0.0005


class Unit:
    def __init__(self, hw, seed, meter=None, fault="", readings="", rail_measured=False):
        self.meter, self.fault = meter or Meter(), fault
        g = self.g = np.random.default_rng(seed)
        v = {n: float(x[0]) for n, x in hw.sample(1, seed=seed).items()}
        self.axis = AXES[seed % 3]
        self.r_cold = v[f"motor.r_{self.axis}_ohm"] + v["driver.r_bridge_ohm"] + g.uniform(0.02, 0.2)
        self.kt, self.copper = v["motor.kt_nm_per_a"], v["motor.copper_g"] * 0.42
        self.friction, self.viscous = v["mechanics.friction_nm"], v["mechanics.viscous_nms"]
        self.j = {"roll": 4e-5, "pitch": 1e-5, "yaw": 6e-5}[self.axis] * g.uniform(0.7, 1.4)
        self.pull = 0 if self.axis == "yaw" else 0.026 * 9.8 * v["mechanics.camera_offset_mm"] / 1000
        self.pull_phase = g.uniform(-math.pi, math.pi)
        self.cogging, self.cog_phase = self.friction * g.uniform(0.05, 0.6), g.uniform(0, 6.28)
        self.rail, self.rail_measured = v["supply.motor_rail_v"], rail_measured
        self.efficiency = v["supply.converter_efficiency"]
        self.zero_error = math.radians(g.normal(0, 4))
        self.r_air, self.r_iron, self.iron = g.uniform(15, 35), v["motor.r_winding_stator_k_w"], g.uniform(4, 9)
        self.base_a = v["electronics.total_w"] / self.efficiency / 12
        self.drift_a, self.drift_s = self.base_a * g.uniform(-0.05, 0.05), g.uniform(100, 600)
        self.flicker_a, self.flicker_s = g.uniform(0.002, 0.012), g.uniform(0.2, 3)
        self.meter_gain, self.meter_offset = 1 + g.normal(0, 0.003), g.normal(0, 0.003)
        # Three readings for this motor, somewhere among nine. The other six belong to still motors.
        self.readings = readings or ("good" if g.random() < 0.6 else "scaled" if g.random() < 0.6 else "dead")
        self.place = g.permutation(9)[:3]
        common = g.normal(1, 0.03) * (1 if self.readings != "scaled" else g.choice([0.4, 0.5, 2.0, 2.5]))
        self.gain = 0.25 * 4096 / 3.3 * common * g.normal(1, 0.015, 3) * g.choice([-1, 1])
        self.offset, self.noise = 2048 + g.normal(0, 25, 9), g.uniform(4, 15)
        self.t = self.flicker = 0.0
        self.angle = self.speed = 0.0       # of the joint. Electrical angle falls as it rises
        self.hold = self.sum = 0.0
        self.warm = self.warm_iron = 0.0

    # --- truth and the one reading by hand

    def truth(self):
        r = self.r_cold
        return {"resistance": r, "resistance_supply": r, "counts_per_a": abs(self.gain.mean()), "kt_from_weight": self.kt, "kt_from_emf": self.kt,
                "torque_per_volt": self.kt / r, "friction_volts": self.friction * r / self.kt, "cogging_volts_rms": self.cogging / math.sqrt(2) * r / self.kt,
                "inertia": self.j, "winding_warmed": self.last_warm}

    def rail_reading(self):
        return (self.rail + self.g.normal(0, 0.02), 0.03) if self.rail_measured else (9.0, 0.22)

    def off(self):
        self.stopped = True

    # --- physics

    def ohm(self):
        return self.r_cold * (1 + 0.00393 * 0.97 * self.warm)

    def phases(self, d, q, field):
        """Phase currents for a vector with d along the electrical angle field. Volts on the 9 V scale."""
        s, r = self.rail / 9, self.ohm()
        volts = [s * (d * math.cos(field - k * 2.0944) - q * math.sin(field - k * 2.0944)) for k in range(3)]
        if self.fault == "order":
            volts[1], volts[2] = volts[2], volts[1]
        if self.fault == "open":
            return [0.0, 0.0, 0.0]
        if self.fault == "one phase":
            i = (volts[1] - volts[2]) / 2 / r
            return [0.0, i, -i]
        # back EMF sits on the q axis of the real rotor
        real = self.rotor()
        emf = -2 / 3 * self.kt * self.speed
        return [(x + emf * math.sin(real - k * 2.0944)) / r for k, x in enumerate(volts)]

    def rotor(self):
        """Real electrical angle of the rotor's field."""
        return -PAIRS * self.angle + self.zero_error + (math.pi if self.fault == "reversed" else 0)

    def torque(self, i):
        """On the joint. Positive lowers the electrical angle."""
        real = self.rotor()
        iq = -2 / 3 * sum(x * math.sin(real - k * 2.0944) for k, x in enumerate(i))
        return -self.kt * iq

    def outside(self, weight):
        load = self.pull * math.sin(self.angle + self.pull_phase) + weight * math.cos(self.angle)
        return load + self.cogging * math.sin(24 * self.angle + self.cog_phase)

    def heat(self, i, dt):
        watts = self.ohm() * sum(x * x for x in i)
        flow = (self.warm - self.warm_iron) / self.r_iron
        self.warm += dt * (watts - flow) / self.copper
        self.warm_iron += dt * (flow - self.warm_iron / self.r_air) / self.iron
        return watts

    def move(self, i, weight):
        force = self.torque(i) - self.outside(weight) - self.viscous * self.speed
        if abs(self.speed) < 0.002 and abs(force) < self.friction:
            self.speed = 0.0
            return
        sign = math.copysign(1, self.speed if abs(self.speed) >= 0.002 else force)
        new = self.speed + DT / self.j * (force - sign * self.friction)
        self.speed = 0.0 if self.speed * new < 0 and abs(force) < self.friction else new
        self.angle += DT * self.speed
        stop = math.radians(24 if self.axis == "roll" else 60)
        if abs(self.angle) > stop:
            self.angle, self.speed = math.copysign(stop, self.angle), 0.0

    # --- steps

    def run(self, step):
        n = int(round(step.seconds / DT))
        still = step.kind == "hold"
        measured = lambda: round(self.angle / (2 * math.pi) * 4096) * 2 * math.pi / 4096
        count, q_v, d_v, rows, fields, watts = [], [], [], [], [], []
        here, warm = measured(), self.warm
        if step.kind == "lock":
            if not hasattr(self, "lock_from"):
                self.lock_from = -PAIRS * here
        elif hasattr(self, "lock_from"):
            del self.lock_from
            self.hold, self.sum = here, 0.0
        old, smooth = here, 0.0
        target0 = self.hold
        if still:
            target0 = self.hold = math.radians(step.angle_deg) / PAIRS if step.volts or step.angle_deg else self.hold
        for k in range(n):
            t = k * DT
            now = measured()
            smooth += 0.06 * ((now - old) / DT - smooth)
            old = now
            d = q = 0.0
            field = -PAIRS * now
            if step.kind == "lock":
                d = step.volts * min(1.0, t / 0.2)
                field = self.lock_from + math.radians(step.angle_deg)
            elif step.kind == "push":
                q = step.volts * (1 if int(10 * k / n) % 4 in (0, 3) else -1)
            else:
                target = target0
                if step.kind == "turn":
                    reach, leg = math.radians(step.angle_deg), math.radians(step.angle_deg) / step.speed_rads
                    u = t / leg         # out, back through the middle, out the other way, home
                    target += reach * (u if u < 1 else 2 - u if u < 3 else u - 4 if u < 4 else 0)
                wrong = target - now
                if still and abs(wrong) < 0.0025:       # 1.5 counts: do not hunt
                    wrong = 0.0
                # Gains fall with the motor's strength, as tuning would make them.
                strength = self.r_cold / self.kt * self.j
                self.sum = max(-1.9, min(1.9, self.sum + 4000 * strength * wrong * DT))
                q = -max(-1.9, min(1.9, 900 * strength * wrong - 45 * strength * smooth + self.sum))
                d = math.copysign(min(abs(step.volts), math.sqrt(4 - q * q)), step.volts)   # 2 V for the whole vector
            i = self.phases(d, q, field)
            self.move(i, step.weight_nm)
            watts.append(self.heat(i, DT))
            if k % 2 == 0:
                count.append(now / (2 * math.pi) * 4096), q_v.append(q), d_v.append(d)
            if k % 4 == 0:
                rows.append(i), fields.append(math.degrees(field))
        if step.kind == "push":
            self.hold, self.sum = measured(), 0.0
        self.last_warm = self.warm - warm if step.seconds > 60 else getattr(self, "last_warm", 0.0)
        return Record(np.array(count), np.array(q_v), np.array(d_v), self.adc(np.array(rows)), np.array(fields), self.supply(np.array(watts)))

    def adc(self, i):
        out = self.offset + self.g.normal(0, self.noise, (len(i), 9))
        if self.readings != "dead":
            out[:, self.place] += i * self.gain
        return np.clip(np.round(out), 0, 4095)

    def supply(self, watts):
        each = int(round(1 / self.meter.rate_hz / DT))
        out = []
        for k in range(0, len(watts) - each + 1, each):
            self.t += each * DT
            keep = math.exp(-each * DT / self.flicker_s)
            self.flicker = keep * self.flicker + math.sqrt(1 - keep**2) * self.g.normal(0, self.flicker_a)
            a = self.base_a + self.drift_a * math.exp(-self.t / self.drift_s) + self.flicker + watts[k:k + each].mean() / self.efficiency / 12
            out.append(round((a * self.meter_gain + self.meter_offset) / self.meter.resolution_a) * self.meter.resolution_a)
        return np.array(out or [np.nan])
