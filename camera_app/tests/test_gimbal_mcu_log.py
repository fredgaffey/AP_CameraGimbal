#!/usr/bin/env python3
"""Reads the .BIN of test_gimbal_mcu_log.cpp with pymavlink, as the usual log tools do."""
from pathlib import Path
import subprocess
import sys
import tempfile
from pymavlink import mavutil

with tempfile.TemporaryDirectory(prefix='apcam-gmcu-') as tmp:
    subprocess.run([sys.argv[1], tmp], check=True, timeout=30)
    reader = mavutil.mavlink_connection(str(next(Path(tmp).glob('*.BIN'))))
    found = {}
    while (m := reader.recv_match()) is not None:
        assert m.get_type() != 'BAD_DATA', m
        found.setdefault(m.get_type(), []).append(m)
events = [(m.Code, m.Det, m.Lost) for m in found['GME']]
assert events == [(4, 14, 0), (6, 1, 0), (3, 2, 2)], events
fast, targets = found['GMF'], found['GMT']
assert len(fast) == len(targets) == 4
assert abs(fast[0].GX - 100) < 0.1 and abs(fast[0].AZ - 9.80665) < 1e-4, fast[0]
assert targets[0].EP == 90 and abs(targets[0].TP - 90) < 0.01 and abs(targets[0].VY + 1.5) < 1e-6, targets[0]
times = [m.TimeUS for m in fast]
assert all(10000 <= b - a <= 10002 for a, b in zip(times, times[1:])), times  # a late frame moves the clock by 2 us
assert abs(found['GMS'][0].Volt - 12.345) < 1e-3 and found['GMX'][0].CtlUS == 126
assert [m.Out for m in found['GML']] == [0, 2, 0]
units = {chr(m.Id): m.Label for m in found['UNIT']}
formats = {m.Type: m for m in found['FMT']}
for m in found['FMTU']:
    assert len(m.UnitIds) == len(m.MultIds) == len(formats[m.FmtType].Format), (formats[m.FmtType], m)
    assert set(m.UnitIds) <= set(units), m
assert len(found['FMTU']) == 6 and units['k'] == 'deg/s'
print('gimbal MCU log: ok')
