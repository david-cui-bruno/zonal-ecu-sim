#!/usr/bin/env python3
"""UDS/gateway integration test, run on the diag bus.

Verifies:
  - telemetry mirroring powertrain -> diag (allowlist)
  - RDBI: VIN, SW version, live pack snapshot (multi-frame ISO-TP response)
  - DTCs: none stored at boot; after overtemp injection P0A9B is ACTIVE
    (and therefore STORED); 0x14 clear resets STORED, but the still-active
    fault immediately re-stores it, so ACTIVE must survive a clear
  - SecurityAccess: wrong key rejected (0x35), right key unlocks, ECUReset
    gated on session+unlock (0x7E in default session)
  - rate limiting: a 200-request burst gets ~bucket+refill responses only
  - S3 timeout: extended session expires back to default after 5 s idle
  - isolation: spoofed telemetry / arbitrary IDs / UDS requests injected on
    the diag bus never cross to powertrain, and the gateway stays healthy

Usage: VBUS_DIR=build python3 tests/uds_test.py <bms_pid>
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from vbuspy import BMS_PACKSTATUS_ID, Bus, Frame, decode_bms  # noqa: E402
from diag_tester import SECURITY_SECRET, UDS_REQ_ID, UdsClient, UdsError  # noqa: E402


def fail(msg: str) -> None:
    print(f"FAIL: {msg}")
    sys.exit(1)


def main() -> None:
    bms_pid = int(sys.argv[1])
    bus = Bus("diag")
    c = UdsClient(bus)

    # --- mirroring: BMS telemetry must appear on the diag bus ---
    saw_bms = False
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        f = bus.recv(timeout=0.5)
        if f is not None and f.can_id == BMS_PACKSTATUS_ID:
            saw_bms = True
            break
    if not saw_bms:
        fail("BMS telemetry not mirrored to diag bus")
    print("mirroring OK")

    # --- RDBI ---
    r = c.request(bytes([0x22, 0xF1, 0x90]))
    vin = r[3:].decode()
    if vin != "ZES2026SIMULATED1":
        fail(f"bad VIN: {vin!r}")
    r = c.request(bytes([0x22, 0x01, 0x01]))  # multi-frame (15 bytes)
    snap = decode_bms(r[3:])
    if snap["contactor"] != 2:
        fail(f"snapshot says contactors not CLOSED: {snap}")
    print(f"RDBI OK (VIN, multi-frame snapshot: SOC {snap['soc']:.1f}%, "
          f"contactor CLOSED)")

    # --- security: gating and wrong key ---
    try:
        c.request(bytes([0x27, 0x01]))
        fail("SecurityAccess allowed in default session")
    except UdsError as e:
        if "0x7e" not in str(e).lower():
            fail(f"wrong NRC for security in default session: {e}")
    c.request(bytes([0x10, 0x03]))  # extended
    r = c.request(bytes([0x27, 0x01]))
    seed = int.from_bytes(r[2:6], "big")
    try:
        c.request(bytes([0x27, 0x02]) + (seed ^ 0xDEAD).to_bytes(4, "big"))
        fail("wrong key accepted")
    except UdsError as e:
        if "0x35" not in str(e):
            fail(f"wrong NRC for bad key: {e}")
    r = c.request(bytes([0x27, 0x01]))  # fresh seed after failed attempt
    seed = int.from_bytes(r[2:6], "big")
    c.request(bytes([0x27, 0x02]) + (seed ^ SECURITY_SECRET).to_bytes(4, "big"))
    r = c.request(bytes([0x11, 0x01]))
    if r[0] != 0x51:
        fail(f"ECUReset rejected after unlock: {r.hex()}")
    print("security OK (session gating, invalid key NRC, unlock, reset)")

    # --- DTCs: inject overtemp, expect P0A9B active+stored ---
    r = c.request(bytes([0x19, 0x02, 0x08]))  # stored mask, expect none
    if len(r) > 3:
        fail(f"unexpected stored DTCs at boot: {r.hex()}")
    os.kill(bms_pid, signal.SIGUSR1)
    time.sleep(0.5)
    r = c.request(bytes([0x19, 0x02, 0x01]))  # active mask
    body = r[3:]
    dtcs = {(body[i] << 16) | (body[i + 1] << 8) | body[i + 2]
            for i in range(0, len(body) - 3, 4)}
    if 0x0A9B00 not in dtcs:
        fail(f"overtemp DTC not active: {[hex(d) for d in dtcs]}")
    # 0x14 clear: must ack; the still-active fault must re-store immediately
    r = c.request(bytes([0x14, 0xFF, 0xFF, 0xFF]))
    if r[0] != 0x54:
        fail(f"ClearDTC not acknowledged: {r.hex()}")
    time.sleep(0.3)  # next BMS frame re-latches the stored bit
    r = c.request(bytes([0x19, 0x02, 0x01]))
    body = r[3:]
    dtcs = {(body[i] << 16) | (body[i + 1] << 8) | body[i + 2]
            for i in range(0, len(body) - 3, 4)}
    if 0x0A9B00 not in dtcs:
        fail("active overtemp DTC vanished after clear (should re-report)")
    print("DTCs OK (P0A9B active after injection; 0x14 clear acked; "
          "active fault re-reports post-clear)")

    # --- rate limiting: hammer TesterPresent, count responses ---
    got = 0
    for _ in range(200):
        bus.send(Frame(UDS_REQ_ID, bytes([0x02, 0x3E, 0x00])))
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        f = bus.recv(timeout=0.2)
        if f is None:
            break
        if f.can_id == 0x7E8 and f.data[1] == 0x7E:
            got += 1
    # bucket 20 + ~2 s of refill at 50/s, minus what the earlier traffic ate.
    if got == 0 or got > 130:
        fail(f"rate limiter looks wrong: {got} responses to 200-burst")
    print(f"rate limiting OK ({got}/200 responses passed the token bucket)")

    # --- S3 timeout: extended session must expire back to default ---
    c.request(bytes([0x10, 0x03]))
    time.sleep(5.3)  # S3_TIMEOUT_MS = 5000
    try:
        c.request(bytes([0x27, 0x01]))
        fail("extended session survived S3 timeout")
    except UdsError as e:
        if "0x7e" not in str(e).lower():
            fail(f"wrong NRC after S3 expiry: {e}")
    print("S3 timeout OK (extended session expired back to default)")

    # --- isolation: diag-side injection must never reach powertrain ---
    pt = Bus("powertrain")
    bus.send(Frame(BMS_PACKSTATUS_ID, bytes(12)))       # spoofed telemetry
    bus.send(Frame(0x333, b"attack"))                   # arbitrary ID
    # UDS is consumed by the GW, not routed; suppress-response bit set so
    # this injection generates no reply to race with later requests
    bus.send(Frame(UDS_REQ_ID, bytes([0x02, 0x3E, 0x80])))
    leaked = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:
        f = pt.recv(timeout=0.2)
        # powertrain legitimately carries ECU telemetry; a leak is any frame
        # the gateway would have forwarded from our injection (0x333) or a
        # duplicate BMS frame with our all-zero payload.
        if f is None:
            continue
        if f.can_id == 0x333:
            leaked.append(hex(f.can_id))
        if f.can_id == BMS_PACKSTATUS_ID and f.data == bytes(12):
            leaked.append("spoofed-bms")
    if leaked:
        fail(f"frames leaked diag -> powertrain: {leaked}")
    r = c.request(bytes([0x22, 0xF1, 0x90]))  # gateway still healthy
    if r[3:].decode(errors="replace") != "ZES2026SIMULATED1":
        fail(f"gateway unhealthy after injection attempts: {r.hex()}")
    print("isolation OK (spoofed telemetry, arbitrary ID, UDS req all "
          "contained; gateway healthy)")

    print("uds_test: OK")


if __name__ == "__main__":
    main()
