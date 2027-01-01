"""Reads the telemetry of bench_stream.h from any stream of bytes."""
import binascii

import numpy as np

COMMAND, SINE = 0x73, 0x77
RECORD = np.dtype([("gyro", "<i2", 3), ("accel", "<i2", 3), ("count", "<u2", 3), ("target", "<i2", 3),
                   ("demand_mv", "<i2", 3), ("added_mv", "<i2")])
HEADER = np.dtype([("layout", "u1"), ("records", "u1"), ("state", "u1"), ("stop", "u1"), ("tick", "<u4"),
                   ("faults", "<u4"), ("gains_id", "<u4"), ("supply_mv", "<u2"), ("temperature_raw", "<i2"),
                   ("current", "<u2", 3), ("control_us", "<u2"), ("late", "<u2"), ("dropped", "<u2")])
TICK_S, RECORD_S = 0.00025, 0.001
SIZE = HEADER.itemsize + 5 * RECORD.itemsize


def gains_id(values):
    """Checksum of the gain floats, as the gimbal must report it."""
    return binascii.crc32(np.asarray(values, "<f4").tobytes())


class Reader:
    def __init__(self):
        self.pending, self.expected, self.lost = b"", None, 0
        self.headers, self.records, self.times, self.sines = [], [], [], []

    def feed(self, data):
        """Returns the headers that arrived. Damaged or foreign bytes are skipped."""
        buf, i, new = self.pending + data, 0, []
        size = 11 + SIZE + 1
        while len(buf) - i >= size:
            if buf[i] == 0xAA and buf[i + 3:i + 5] == b"\x10\x55" and buf[i + 10] == SINE and buf[i + 27] == 0x66:
                self.sines.append(np.frombuffer(buf, "<f4", 3, i + 11))     # hz, real, imaginary
                i += 28
                continue
            if not (buf[i] == 0xAA and buf[i + 3] == SIZE and buf[i + 4] == 0x55 and buf[i + 10] == COMMAND
                    and buf[i + size - 1] == 0x66 and buf[i + 11] == 1 and buf[i + 12] == 5):
                i += 1
                continue
            number = buf[i + 5] | buf[i + 6] << 8
            if self.expected is not None:
                self.lost += (number - self.expected) & 0xFFFF
            self.expected = (number + 1) & 0xFFFF
            head = np.frombuffer(buf, HEADER, 1, i + 11)[0]
            self.headers.append(head)
            self.records.append(np.frombuffer(buf, RECORD, 5, i + 11 + HEADER.itemsize))
            self.times.append(int(head["tick"]) * TICK_S + np.arange(5) * RECORD_S)
            new.append(head)
            i += size
        self.pending = buf[i:]
        return new

    def arrays(self):
        """Time in s on the gimbal's clock, records and headers."""
        if not self.headers:
            return np.empty(0), np.empty(0, RECORD), np.empty(0, HEADER)
        return np.concatenate(self.times), np.concatenate(self.records), np.array(self.headers)


def fill_gaps(t, record):
    """Even 1 kHz samples. A lost frame is 5 ms: its gyro is filled by a straight line."""
    even = np.arange(round(t[0] * 1000), round(t[-1] * 1000) + 1) / 1000
    if len(even) == len(t):
        return even, record
    where = np.clip(np.searchsorted(t, even - 1e-4), 0, len(t) - 1)
    out = record[where].copy()
    for i in range(3):
        out["gyro"][:, i] = np.interp(even, t, record["gyro"][:, i])
    return even, out
