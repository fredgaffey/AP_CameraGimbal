"""Record what ArduPilot tells a MAVLink gimbal while it flies, from a software-in-the-loop copter.

Usage: record_sitl.py ARDUCOPTER COPTER_PARM OUTPUT.csv     needs pymavlink
One row per AUTOPILOT_STATE_FOR_GIMBAL_DEVICE at 50 Hz, the rate AP_Mount asks for, of four flights:
yaw turns by stick, turns given up at once, a mission with corners, and hovering in strong wind.
Angles are 1e-5 rad, rates 1e-4 rad/s, speeds 1e-2 m/s. NED, as sent.
"""
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

MESSAGE = 286


def main(binary, parameters, output):
    folder = tempfile.mkdtemp(prefix="gimbal-sitl-")
    sim = subprocess.Popen([binary, "--model", "quad", "--speedup", "4", "-I7", "--defaults", parameters,
                            "--home", "-35.363261,149.165230,584,90"], cwd=folder, env={**os.environ, "HOME": folder},
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rows = []
    try:
        time.sleep(2)
        link = mavutil.mavlink_connection("tcp:127.0.0.1:5830", source_system=255, dialect="ardupilotmega", retries=20)
        link.wait_heartbeat(timeout=60)
        state = {"kind": None, "sticks": (1500, 1500, 1000, 1500), "sent": 0.0, "t": 0.0}

        def pump(seconds=None, until=None, limit=120):
            begin = state["t"]
            wall = time.time()
            while time.time() - wall < limit:
                if time.time() - state["sent"] > 0.05:
                    roll, pitch, throttle, yaw = state["sticks"]
                    link.mav.rc_channels_override_send(1, 1, roll, pitch, throttle, yaw, 0, 0, 0, 0)
                    state["sent"] = time.time()
                m = link.recv_match(blocking=True, timeout=0.2)
                if m is None:
                    continue
                if m.get_type() == "STATUSTEXT":
                    print(m.text, file=sys.stderr)
                if m.get_msgId() == MESSAGE:
                    state["t"] = m.time_boot_us * 1e-6
                    if state["kind"]:
                        w, x, y, z = m.q
                        angle = (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                                 math.asin(max(-1, min(1, 2 * (w * y - x * z)))),
                                 math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
                        rows.append([state["kind"], round(m.time_boot_us / 1000)] + [round(a * 1e5) for a in angle] +
                                    [round(m.feed_forward_angular_velocity_z * 1e4), round(m.angular_velocity_z * 1e4)] +
                                    [round(v * 100) for v in (m.vx, m.vy, m.vz)])
                if (until and until(m)) or (seconds and state["t"] - begin >= seconds):
                    return True
            return False

        def command(number, *values):
            link.mav.command_long_send(1, 1, number, 0, *(list(values) + [0] * (7 - len(values))))

        def mode(name):
            link.set_mode(link.mode_mapping()[name])
            pump(1)

        def parameter(name, value):
            link.mav.param_set_send(1, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)
            pump(0.3)

        command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, MESSAGE, 20000)
        pump(25)
        mode("GUIDED")
        for _ in range(60):
            command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if pump(2, lambda m: m.get_type() == "HEARTBEAT" and m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED):
                if link.motors_armed():
                    break
        if not link.motors_armed():
            raise SystemExit("the vehicle did not arm")
        command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 30)
        pump(8)
        state["sticks"] = (1500, 1500, 1500, 1500)
        pump(7)
        mode("LOITER")
        pump(3)
        state["kind"] = "turns"
        for yaw, seconds in ((1700, 2), (1500, 3), (1200, 2), (1500, 3), (1900, 1.5), (1500, 3), (1350, 4), (1500, 3)):
            state["sticks"] = (1500, 1500, 1500, yaw)
            pump(seconds)
        state["kind"] = "aborted"
        for yaw, seconds in ((1900, 0.25), (1500, 2), (1100, 0.3), (1900, 0.3), (1500, 2), (1800, 0.15), (1500, 2),
                             (1150, 0.5), (1850, 0.5), (1500, 2.5), (1900, 0.2), (1500, 2), (1100, 0.2), (1500, 2.5)):
            state["sticks"] = (1500, 1500, 1500, yaw)
            pump(seconds)
        state["kind"] = None
        mode("GUIDED")
        here = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
        if here is None:
            command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, 33, 200000)
            here = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=20)
        state["kind"] = "corners"
        for north, east in ((40, 0), (40, 40), (0, 40), (0, 0)):
            link.mav.set_position_target_global_int_send(
                0, 1, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b110111111000, here.lat + int(north * 90),
                here.lon + int(east * 110), 30, 0, 0, 0, 0, 0, 0, 0, 0)
            pump(8)
        state["kind"] = None
        mode("LOITER")
        parameter("SIM_WIND_SPD", 5)
        parameter("SIM_WIND_TURB", 4)
        pump(8)
        state["kind"] = "wind"
        pump(25)
    finally:
        sim.terminate()
        sim.wait(10)
    with open(output, "w") as file:
        file.write("flight,ms,roll,pitch,yaw,target_yaw_rate,yaw_rate,vn,ve,vd\n")
        file.writelines(",".join(map(str, row)) + "\n" for row in rows)
    print(Path(output).stat().st_size, "bytes", {k: sum(r[0] == k for r in rows) for k in ("turns", "aborted", "corners", "wind")})


if __name__ == "__main__":
    main(*sys.argv[1:])
