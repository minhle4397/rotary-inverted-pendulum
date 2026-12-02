"""Decoder for the firmware telemetry stream (see firmware/App/services/telemetry.h).

Frame: 0xA5 0x5A | LEN | TYPE | PAYLOAD[LEN] | CRC16-CCITT-FALSE(LEN..PAYLOAD), little-endian.
Used for both the SIL output file and the live serial port (tools/rip_monitor.py).
"""
from __future__ import annotations

import binascii
import struct

import numpy as np

SOF = b"\xa5\x5a"
TYPE_SAMPLE = 0x01
TYPE_TEXT = 0x02
SAMPLE_FMT = "<I7fBBHH"  # 38 bytes
SAMPLE_FIELDS = ("tick", "theta", "alpha", "dtheta", "dalpha", "V", "i", "E",
                 "app_state", "mode", "faults", "exec_us")
APP_STATES = {0: "IDLE", 1: "ARMING", 2: "RUN", 3: "FAULT"}
CTRL_MODES = {0: "SWINGUP", 1: "BALANCE", 2: "OPENLOOP", 255: "OFF"}
FAULT_BITS = {0: "ESTOP", 1: "ARM_LIMIT", 2: "OVERCURRENT", 3: "DRIVER", 4: "OVERSPEED", 5: "OVERRUN"}


def crc16(data: bytes) -> int:
    return binascii.crc_hqx(data, 0xFFFF)


class FrameDecoder:
    """Incremental decoder: feed() arbitrary byte chunks, get complete frames."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SOF)
            if i < 0:
                del self.buf[:-1]
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 6:
                break
            n = self.buf[2]
            if len(self.buf) < n + 6:
                break
            body = bytes(self.buf[2:4 + n])
            crc = self.buf[4 + n] | (self.buf[5 + n] << 8)
            if crc16(body) == crc:
                out.append((self.buf[3], bytes(self.buf[4:4 + n])))
                del self.buf[:n + 6]
            else:
                self.crc_errors += 1
                del self.buf[:1]  # resync
        return out


def decode_sample(payload: bytes) -> dict:
    return dict(zip(SAMPLE_FIELDS, struct.unpack(SAMPLE_FMT, payload)))


def decode_stream(data: bytes):
    """Decode a complete byte stream -> (samples as dict of numpy arrays, list of text messages)."""
    dec = FrameDecoder()
    rows, texts = [], []
    for typ, payload in dec.feed(data):
        if typ == TYPE_SAMPLE and len(payload) == struct.calcsize(SAMPLE_FMT):
            rows.append(struct.unpack(SAMPLE_FMT, payload))
        elif typ == TYPE_TEXT:
            texts.append(payload.decode("ascii", errors="replace"))
    arr = np.array(rows, dtype=float) if rows else np.zeros((0, len(SAMPLE_FIELDS)))
    samples = {k: arr[:, j] for j, k in enumerate(SAMPLE_FIELDS)}
    samples["t"] = samples["tick"] * 1e-3
    return samples, texts, dec.crc_errors


def fault_names(mask: int) -> str:
    return ",".join(n for b, n in FAULT_BITS.items() if mask & (1 << b)) or "none"
