"""Lumped thermal network of the gimbal. Solves many samples at once.

C dT/dt = Q(T) - K(T) T, backward Euler. Loss and air cooling use the last temperature.
Every winding is two nodes: a still rotor can heat one phase twice as much as the others.
"""
import numpy as np

from hardware import extent_mm, load, mass_kg

AXES = ("yaw", "roll", "pitch")
NODES = [f"{p}_{a}" for a in AXES for p in ("hot", "cool", "stator", "bracket", "bell", "driver")]
NODES += ["base", "main", "mcu", "video", "arm_yaw", "arm_roll", "camera", "sensor", "imu"]
ID = {n: i for i, n in enumerate(NODES)}
LINK = {"yaw": ("base", "arm_yaw"), "roll": ("arm_yaw", "arm_roll"), "pitch": ("arm_roll", "camera")}
LIMIT = {"hot": "winding", "bell": "magnet", "bracket": "bracket", "driver": "driver", "mcu": "mcu",
         "video": "soc", "sensor": "sensor", "imu": "imu"}
SIGMA = 5.670374e-8
KELVIN = 273.15


def limit_of(node):
    return LIMIT.get(node.split("_")[0])


def air_area_m2(hw):
    """Outer surface per node. Motors lose half their rim, and the face that no arm covers, to the air."""
    rim = 2 * np.pi * 0.011 * 0.008
    area = {}
    for a in AXES:
        area[f"bell_{a}"], area[f"bracket_{a}"] = 0.75 * rim, 0.25 * rim + np.pi * 0.011**2
    for name in ("base", "arm_yaw", "arm_roll", "camera"):
        total = 0.0
        for p in hw.parts:
            if p["node"] != name or p["size"] == [38, 38, 1]:
                continue
            x, y, z = 2 * extent_mm(p) / 1000
            # the frame adds a rim around the base, the lens its front and side
            total += 2 * (x * y + y * z + z * x) if p["shape"] in ("box", "shell") else 0
            total += 2 * (x * y - 0.044**2) if p["shape"] == "frame" else 0
            total += 2 * np.pi * 0.008 * 0.009 if p["shape"] == "tube" else 0
        covered = {"base": 1, "arm_yaw": 2, "arm_roll": 2, "camera": 1}[name]
        area[name] = total - covered * np.pi * 0.011**2
    return area


class Network:
    def __init__(self, hw, values):
        self.v = v = values
        self.n = n = len(next(iter(v.values())))
        self.area = np.zeros((n, len(NODES)))
        for name, a in air_area_m2(hw).items():
            self.area[:, ID[name]] = a
        self.c = np.zeros((n, len(NODES)))
        self.edges = []
        k_arm, k_cam = v["material.k_arm_w_mk"], v["material.k_camera_w_mk"]
        for p in hw.parts:
            alloy, plastic = (mass_kg(hw, p, k_arm=k, k_camera=k) * hw.material(p["material"], k_arm=k, k_camera=k)["c"]
                              for k in (100, 0.25))
            k = {"ARM": k_arm, "CAMERA": k_cam}.get(p["material"])
            heat = np.full(n, alloy) if k is None else np.where(k > 10, alloy, plastic)
            node, _, axis = p["node"].partition("_")
            if node == "winding":  # copper by its own value, the teeth go with the iron
                copper = v["motor.copper_g"] * 1e-3 * 385 * 1.1  # enamel and varnish add a tenth
                self.c[:, ID["hot_" + axis]] = copper / 3
                self.c[:, ID["cool_" + axis]] = copper * 2 / 3
                self.c[:, ID["stator_" + axis]] += heat / 2 * v["motor.iron_g_scale"]
            elif node in ("stator", "bell", "bracket", "bearing", "gap"):
                self.c[:, ID[("stator_" if node in ("bearing", "gap") else node + "_") + axis]] += heat * v["motor.iron_g_scale"]
            elif node == "driver":
                self.c[:, ID[p["node"]]] = v["driver.c_j_k"]
            elif node == "imu":
                self.c[:, ID["imu"]] = v["electronics.c_imu_j_k"]
            else:
                self.c[:, ID["video" if node == "soc" else p["node"]]] += heat
        for a in AXES:
            inner, outer = LINK[a]
            g = 1 / v["motor.r_winding_stator_k_w"]
            self.join("hot_" + a, "stator_" + a, g / 3)
            self.join("cool_" + a, "stator_" + a, g * 2 / 3)
            self.join("hot_" + a, "cool_" + a, g / 6)
            self.join("stator_" + a, "bracket_" + a, v["motor.g_stator_bracket_w_k"])
            self.join("stator_" + a, "bell_" + a, v["motor.g_gap_w_k"] + v["motor.g_bearing_w_k"])
            for part, link in (("bracket_", inner), ("bell_", outer)):
                self.join(part + a, link, self.spread(link, v))
            self.join("driver_" + a, "main", v["driver.g_board_w_k"])
        e = "electronics."
        self.soc_rise_k_w = 1 / (v[e + "g_soc_video_w_k"] + v[e + "g_soc_base_w_k"])  # junction above its board
        self.join("video", "base", v[e + "g_soc_base_w_k"])
        self.join("main", "base", v[e + "g_main_base_w_k"])
        self.join("main", "video", v[e + "g_main_video_w_k"])
        self.join("mcu", "main", v[e + "g_mcu_board_w_k"])
        self.join("sensor", "camera", v[e + "g_sensor_camera_w_k"])
        self.join("imu", "sensor", v[e + "g_imu_sensor_w_k"])
        self.join("imu", "camera", v[e + "g_imu_camera_w_k"])
        self.k = np.zeros((n, len(NODES), len(NODES)))
        for i, j, g in self.edges:
            self.k[:, i, j] -= g
            self.k[:, j, i] -= g
            self.k[:, i, i] += g
            self.k[:, j, j] += g

    def join(self, a, b, g):
        self.edges.append((ID[a], ID[b], np.broadcast_to(g, (self.n,))))

    @staticmethod
    def spread(link, v):
        """Joint in series with the plate around it: a disc of 11 mm in a plate reaching 20 mm, 2 mm thick."""
        k = v["material.k_base_w_mk"] if link == "base" else v["material.k_camera_w_mk" if link == "camera" else "material.k_arm_w_mk"]
        thick = 0.001 if link == "camera" else 0.002
        plate = 2 * np.pi * k * thick / np.log(20 / 11) + k * np.pi * 0.011**2 / 0.02
        return 1 / (1 / v["motor.g_mount_w_k"] + 1 / plate)

    def film(self, t, air, wind):
        """W/(m2 K) from every surface to the air: free, forced and radiated."""
        rise = np.abs(t - air[:, None])
        free = self.v["air.natural_factor"][:, None] * (rise / 0.03) ** 0.25
        forced = self.v["air.h_forced_5ms_w_m2k"][:, None] * np.sqrt(wind[:, None] / 5)
        a, b = t + KELVIN, air[:, None] + KELVIN
        radiated = self.v["material.emissivity"][:, None] * SIGMA * (a * a + b * b) * (a + b)
        return np.cbrt(free**3 + forced**3) + radiated

    def heat(self, t, volts, sun, heater):
        v, q = self.v, np.zeros_like(t)
        for i, a in enumerate(AXES):
            hot, cool, drv = ID["hot_" + a], ID["cool_" + a], ID["driver_" + a]
            warm = lambda node, coefficient: 1 + coefficient * (t[:, node] - 25)
            r_hot = v[f"motor.r_{a}_ohm"] * warm(hot, v["motor.copper_tempco_per_k"])
            r_cool = v[f"motor.r_{a}_ohm"] * warm(cool, v["motor.copper_tempco_per_k"])
            bridge = v["driver.r_bridge_ohm"] * warm(drv, v["driver.r_bridge_tempco_per_k"])
            share = v["motor.hot_phase_share"]
            amps = volts[:, i] / (share * r_hot + (1 - share) * r_cool + bridge)  # phase peak
            q[:, hot] += 1.5 * amps**2 * r_hot * share
            q[:, cool] += 1.5 * amps**2 * r_cool * (1 - share)
            q[:, drv] += 1.5 * amps**2 * bridge + v["driver.idle_w"]
        e, total = "electronics.", v["electronics.total_w"]
        q[:, ID["video"]] += total * v[e + "soc_share"]
        q[:, ID["sensor"]] += total * v[e + "sensor_share"]
        q[:, ID["mcu"]] += v[e + "mcu_w"]
        q[:, ID["main"]] += np.maximum(total * (1 - v[e + "soc_share"] - v[e + "sensor_share"]) - v[e + "mcu_w"], 0)
        q[:, ID["imu"]] += v[e + "imu_w"] + heater * v[e + "heater_w"]
        # The sun sees about a quarter of a convex body's surface.
        return q + sun[:, None] * v["material.solar_absorption"][:, None] * self.area / 4

    def step(self, t, dt, volts, air, wind=0.0, sun=0.0, heater=0.0):
        air, wind, sun = (np.broadcast_to(np.asarray(x, float), (self.n,)) for x in (air, wind, sun))
        volts = np.broadcast_to(np.asarray(volts, float), (self.n, 3))
        loss = self.film(t, air, wind) * self.area
        store = self.c / dt
        a = self.k.copy()
        d = np.arange(len(NODES))
        a[:, d, d] += loss + store
        b = store * t + loss * air[:, None] + self.heat(t, volts, sun, heater)
        return np.linalg.solve(a, b[..., None])[..., 0]

    def steady(self, volts, air, **kw):
        t = np.broadcast_to(np.asarray(air, float), (self.n,))[:, None] + np.full((self.n, len(NODES)), 5.0)
        for _ in range(60):
            new = self.step(t, 1e9, volts, air, **kw)
            if np.abs(new - t).max() < 1e-4:
                break
            t = 0.5 * t + 0.5 * new if _ < 40 else new
        return new

    def run(self, t, volts, air, times, first_dt=0.25, **kw):
        """Temperatures at the given times. The step grows slowly after the windings have settled."""
        now = 0.0
        for end in times:
            while now < end - 1e-9:
                dt = min(first_dt * max(1.0, now / 40), end - now)
                t = self.step(t, dt, volts, air, **kw)
                now += dt
                yield now, t, now >= end - 1e-9


def junctions(net, t, air):
    """Node temperatures with the image processor's own rise above its board added to video,
    and the motors corrected for what the network leaves out."""
    t = t.copy()
    motors = [ID[f"{p}_{a}"] for a in AXES for p in ("hot", "cool", "stator", "bracket", "bell")]
    t[:, motors] += (net.v["model.motor_rise_factor"] - 1)[:, None] * (t[:, motors] - np.reshape(air, (-1, 1)))
    t[:, ID["video"]] += net.v["electronics.total_w"] * net.v["electronics.soc_share"] * net.soc_rise_k_w
    return t


if __name__ == "__main__":
    hw = load("siyi_a8")
    net = Network(hw, hw.best())
    for volts in (0, 1.9, 5):
        t = junctions(net, net.steady([[0, 0, volts]], 25.0), 25.0)[0]
        print(f"pitch held at {volts} V, 25 degC, for ever:", ", ".join(f"{n} {x:.0f}" for n, x in zip(NODES, t)))
