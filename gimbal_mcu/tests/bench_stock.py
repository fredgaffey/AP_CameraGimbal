"""Fly the original stock program over the benchmark, to show that the law "stock" stands for it.

Usage: bench_stock.py LIBRARY SEED KIND...    prints JSON lines like bench_control, law "original"
Needs the private evidence folder, like compare_stock.py.
"""
import ctypes as C
import json
import math
import struct
import sys

from compare_stock import EVIDENCE


def fly(library, seed, kind):
    sys.path.insert(0, str(EVIDENCE / "claude-control"))
    from replay import Replay
    r, lib = Replay(), C.CDLL(library)
    lib.bench_new.restype = C.c_void_p
    run = C.c_void_p(lib.bench_new(seed, kind.encode()))
    D3, D5 = C.c_double * 3, C.c_double * 5
    acc, gyro, joint, command, message, q = D3(), D3(), D3(), D3(), D5(), (C.c_float * 3)()
    mode, tick = 2, 0
    while lib.bench_tick(run, q, int(mode == 0), acc, gyro, joint, command, message):
        tick += 1
        if tick == 4800:  # after it has loaded its saved mode
            r.set_motion_mode(int(lib.bench_follow(run)))
        if command[0] == 1:
            r.set_angle(command[1], command[2])
        elif command[0] == 2:
            r.set_speed(round(command[1] / 75 * 100), -round(command[2] / 75 * 100))  # whole percents
        if message[0]:
            w, x, y, z = message[1:]
            euler = (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                     math.asin(max(-1, min(1, 2 * (w * y - x * z)))),
                     math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
            r.u.mem_write(0x2000310C, struct.pack("<I6f", 0, *euler, 0, 0, 0))
            count = struct.unpack("<H", r.u.mem_read(0x2000029A, 2))[0]
            r.u.mem_write(0x2000029A, struct.pack("<H", count + 1))
        o = r.tick(acc=tuple(acc), gyro=tuple(gyro), joint=(joint[1], joint[0], joint[2]))
        q[:] = (o["v_roll"], o["v_pitch"], o["v_yaw"])
        mode = o["control_mode"]
    text = C.create_string_buffer(1024)
    lib.bench_result(run, text, 1024)
    lib.bench_free(run)
    return '{"seed": %d, "law": "original", "faults": 0, %s' % (seed, text.value.decode())


if __name__ == "__main__":
    for name in sys.argv[3:]:
        line = fly(sys.argv[1], int(sys.argv[2]), name)
        json.loads(line)
        print(line, flush=True)
