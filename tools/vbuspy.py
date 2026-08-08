"""Python client for the vbus broker + DBC-lite decoding for tests/tools.

Mirrors vbus/vbus.h: fixed-size 72-byte frames over a Unix stream socket.
"""
from __future__ import annotations

import os
import socket
import struct
import time
from dataclasses import dataclass

FRAME_FMT = "<IBB2x64s"
FRAME_SIZE = struct.calcsize(FRAME_FMT)
assert FRAME_SIZE == 72


@dataclass
class Frame:
    can_id: int
    data: bytes  # exactly `len` payload bytes
    flags: int = 1


class Bus:
    def __init__(self, name: str, vbus_dir: str | None = None):
        d = vbus_dir or os.environ.get("VBUS_DIR", "/tmp")
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.connect(f"{d}/vbus-{name}.sock")
        self._buf = b""

    def send(self, f: Frame) -> None:
        data = f.data.ljust(64, b"\x00")
        self.sock.sendall(struct.pack(FRAME_FMT, f.can_id, len(f.data), f.flags, data))

    def recv(self, timeout: float | None = 1.0) -> Frame | None:
        deadline = None if timeout is None else time.monotonic() + timeout
        while len(self._buf) < FRAME_SIZE:
            if deadline is not None:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.sock.settimeout(left)
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                return None
            if not chunk:
                raise ConnectionError("bus gone")
            self._buf += chunk
        raw, self._buf = self._buf[:FRAME_SIZE], self._buf[FRAME_SIZE:]
        can_id, dlen, flags, data = struct.unpack(FRAME_FMT, raw)
        return Frame(can_id=can_id, data=data[:dlen], flags=flags)

    def close(self) -> None:
        self.sock.close()


# --- minimal signal decoding (little-endian bitfields, mirrors dbcgen) ---

def get_bits(data: bytes, start: int, length: int) -> int:
    v = 0
    for i in range(length):
        bit = start + i
        v |= ((data[bit // 8] >> (bit % 8)) & 1) << i
    return v


def sext(v: int, length: int) -> int:
    if v & (1 << (length - 1)):
        v -= 1 << length
    return v


def crc8_j1850(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def frame_crc_ok(payload: bytes, dlc: int) -> bool:
    if len(payload) < dlc:
        return False
    zeroed = payload[: dlc - 1] + b"\x00"
    return crc8_j1850(zeroed) == payload[dlc - 1]


# Message IDs (keep in sync with dbc/powertrain.dbc)
BMS_PACKSTATUS_ID = 0x101
VCU_TORQUECMD_ID = 0x110
SNS_WHEELSPEED_ID = 0x120
SNS_IMU_ID = 0x121


def decode_bms(d: bytes) -> dict:
    return {
        "pack_v": get_bits(d, 0, 16) * 0.01,
        "pack_a": sext(get_bits(d, 16, 16), 16) * 0.1,
        "soc": get_bits(d, 32, 8) * 0.4,
        "max_temp": get_bits(d, 40, 8) - 40,
        "min_mv": get_bits(d, 48, 12) + 2000,
        "max_mv": get_bits(d, 60, 12) + 2000,
        "contactor": get_bits(d, 72, 3),
        "faults": get_bits(d, 75, 8),
        "counter": get_bits(d, 83, 4),
    }


def decode_vcu(d: bytes) -> dict:
    return {
        "torque_req": sext(get_bits(d, 0, 16), 16) * 0.1,
        "torque_limit": get_bits(d, 16, 16) * 0.1,
        "mode": get_bits(d, 32, 3),
        "degraded": get_bits(d, 35, 4),
        "counter": get_bits(d, 40, 4),
    }


def decode_wheelspeed(d: bytes) -> dict:
    return {
        "fl": get_bits(d, 0, 16) * 0.01,
        "fr": get_bits(d, 16, 16) * 0.01,
        "rl": get_bits(d, 32, 16) * 0.01,
        "rr": get_bits(d, 48, 16) * 0.01,
        "counter": get_bits(d, 64, 4),
    }
