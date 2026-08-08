#!/usr/bin/env python3
"""Diagnostic tester: UDS (ISO 14229) client over ISO-TP on the diag bus.

Usage:
  VBUS_DIR=build python3 tools/diag_tester.py vin
  VBUS_DIR=build python3 tools/diag_tester.py snapshot     # live pack data
  VBUS_DIR=build python3 tools/diag_tester.py dtcs
  VBUS_DIR=build python3 tools/diag_tester.py clear-dtcs
  VBUS_DIR=build python3 tools/diag_tester.py unlock       # seed/key demo
  VBUS_DIR=build python3 tools/diag_tester.py monitor      # bus analyzer
"""
from __future__ import annotations

import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
from vbuspy import (  # noqa: E402
    BMS_PACKSTATUS_ID, SNS_IMU_ID, SNS_WHEELSPEED_ID, VCU_TORQUECMD_ID,
    Bus, Frame, decode_bms, decode_vcu, decode_wheelspeed,
)

UDS_REQ_ID = 0x7E0
UDS_RESP_ID = 0x7E8
SECURITY_SECRET = 0xC0FFEE42

CONTACTOR = {0: "OPEN", 1: "PRECHARGE", 2: "CLOSED", 3: "FAULT_LATCHED"}
MODE = {0: "PARK", 1: "NEUTRAL", 2: "DRIVE", 3: "REVERSE", 4: "LIMP"}
DEGRADED = {0: "NONE", 1: "BMS_STALE", 2: "SENSOR_STALE", 3: "BMS_FAULT",
            4: "OVERTEMP_DERATE"}
NRC = {0x11: "serviceNotSupported", 0x12: "subFunctionNotSupported",
       0x13: "incorrectMessageLength", 0x24: "requestSequenceError",
       0x31: "requestOutOfRange", 0x33: "securityAccessDenied",
       0x35: "invalidKey", 0x7E: "subFunctionNotSupportedInActiveSession"}


class UdsError(RuntimeError):
    pass


class UdsClient:
    """ISO-TP transport + UDS request/response. Single-frame TX is enough
    for every request we send; RX handles SF and FF/CF reassembly."""

    def __init__(self, bus: Bus):
        self.bus = bus

    def _send_sf(self, payload: bytes) -> None:
        assert len(payload) <= 7
        self.bus.send(Frame(UDS_REQ_ID, bytes([len(payload)]) + payload))

    def _recv_frame(self, timeout: float) -> bytes | None:
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            f = self.bus.recv(timeout=left)
            if f is not None and f.can_id == UDS_RESP_ID:
                return f.data

    def request(self, payload: bytes, timeout: float = 1.0) -> bytes:
        self._send_sf(payload)
        while True:
            d = self._recv_frame(timeout)
            if d is None:
                raise UdsError("timeout waiting for UDS response")
            pci = d[0] >> 4
            if pci == 0x0:  # SF
                resp = d[1 : 1 + (d[0] & 0x0F)]
            elif pci == 0x1:  # FF + CFs
                total = ((d[0] & 0x0F) << 8) | d[1]
                buf = bytearray(d[2:8])
                sn = 1
                while len(buf) < total:
                    cf = self._recv_frame(timeout)
                    if cf is None:
                        raise UdsError("timeout mid ISO-TP transfer")
                    if cf[0] >> 4 == 0x3:  # our own FC echoes back? no: skip
                        continue
                    if cf[0] >> 4 != 0x2 or (cf[0] & 0x0F) != (sn & 0x0F):
                        raise UdsError(f"ISO-TP sequence error: {cf[0]:#x}")
                    buf += cf[1:8]
                    sn += 1
                resp = bytes(buf[:total])
            elif pci == 0x3:  # gateway's FC for a multi-frame we sent: ignore
                continue
            else:
                raise UdsError(f"unexpected PCI {d[0]:#x}")
            if resp[0] == 0x7F:
                if resp[2] == 0x78:  # responsePending: keep waiting
                    continue
                raise UdsError(
                    f"NRC {resp[2]:#04x} ({NRC.get(resp[2], '?')}) for SID {resp[1]:#04x}")
            return resp


def cmd_vin(c: UdsClient) -> None:
    r = c.request(bytes([0x22, 0xF1, 0x90]))
    print(f"VIN: {r[3:].decode()}")
    r = c.request(bytes([0x22, 0xF1, 0x95]))
    print(f"SW:  {r[3:].decode()}")


def cmd_snapshot(c: UdsClient) -> None:
    r = c.request(bytes([0x22, 0x01, 0x01]))
    s = decode_bms(r[3:])
    print(f"pack {s['pack_v']:.1f} V  {s['pack_a']:.1f} A  SOC {s['soc']:.1f}%")
    print(f"cells {s['min_mv']}-{s['max_mv']} mV  max temp {s['max_temp']} C")
    print(f"contactor {CONTACTOR.get(s['contactor'], s['contactor'])}  "
          f"faults 0x{s['faults']:02X}")


def cmd_dtcs(c: UdsClient) -> None:
    r = c.request(bytes([0x19, 0x02, 0xFF]))
    body = r[3:]
    if not body:
        print("no DTCs")
        return
    for i in range(0, len(body) - 3, 4):
        dtc = (body[i] << 16) | (body[i + 1] << 8) | body[i + 2]
        status = body[i + 3]
        flags = []
        if status & 0x01:
            flags.append("ACTIVE")
        if status & 0x08:
            flags.append("STORED")
        print(f"DTC {dtc:06X}  status 0x{status:02X} [{'|'.join(flags)}]")


def cmd_clear(c: UdsClient) -> None:
    c.request(bytes([0x14, 0xFF, 0xFF, 0xFF]))
    print("DTCs cleared")


def cmd_unlock(c: UdsClient) -> None:
    c.request(bytes([0x10, 0x03]))
    print("session: extended")
    r = c.request(bytes([0x27, 0x01]))
    seed = int.from_bytes(r[2:6], "big")
    key = seed ^ SECURITY_SECRET
    print(f"seed {seed:#010x} -> key {key:#010x}")
    c.request(bytes([0x27, 0x02]) + key.to_bytes(4, "big"))
    print("security: unlocked")
    r = c.request(bytes([0x11, 0x01]))
    print("ECU reset accepted")


def cmd_monitor(bus: Bus, seconds: float = 10.0) -> None:
    """Bus analyzer: decode all mirrored telemetry with per-ID stats."""
    counts: dict[int, int] = {}
    t0 = time.monotonic()
    last_print = 0.0
    while time.monotonic() - t0 < seconds:
        f = bus.recv(timeout=0.2)
        if f is None:
            continue
        counts[f.can_id] = counts.get(f.can_id, 0) + 1
        now = time.monotonic() - t0
        if now - last_print < 0.5:
            continue
        last_print = now
        if f.can_id == BMS_PACKSTATUS_ID:
            s = decode_bms(f.data)
            print(f"[{now:5.1f}s] BMS  SOC {s['soc']:5.1f}%  {s['pack_a']:7.1f} A  "
                  f"{s['max_temp']:3d} C  {CONTACTOR.get(s['contactor'], '?'):13s} "
                  f"faults 0x{s['faults']:02X}")
        elif f.can_id == VCU_TORQUECMD_ID:
            s = decode_vcu(f.data)
            print(f"[{now:5.1f}s] VCU  {MODE.get(s['mode'], '?'):7s} "
                  f"req {s['torque_req']:6.1f} Nm  lim {s['torque_limit']:6.1f} Nm  "
                  f"degraded {DEGRADED.get(s['degraded'], '?')}")
        elif f.can_id == SNS_WHEELSPEED_ID:
            s = decode_wheelspeed(f.data)
            print(f"[{now:5.1f}s] SNS  {s['fl']:5.1f} km/h")
    total = sum(counts.values())
    rate = total / max(seconds, 1e-9)
    print(f"\n{total} frames in {seconds:.0f} s ({rate:.0f} fps): " +
          "  ".join(f"0x{i:X}={n}" for i, n in sorted(counts.items())))


def main() -> None:
    cmd = sys.argv[1] if len(sys.argv) > 1 else "monitor"
    bus = Bus("diag")
    c = UdsClient(bus)
    if cmd == "vin":
        cmd_vin(c)
    elif cmd == "snapshot":
        cmd_snapshot(c)
    elif cmd == "dtcs":
        cmd_dtcs(c)
    elif cmd == "clear-dtcs":
        cmd_clear(c)
    elif cmd == "unlock":
        cmd_unlock(c)
    elif cmd == "monitor":
        secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
        cmd_monitor(bus, secs)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
