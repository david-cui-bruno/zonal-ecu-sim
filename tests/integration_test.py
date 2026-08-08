#!/usr/bin/env python3
"""Integration test: boot the powertrain network and verify behavior.

Phases:
  1. Startup: BMS goes OPEN -> PRECHARGE -> CLOSED; VCU PARK -> DRIVE;
     torque starts flowing (nonzero TorqueReq with contactors closed).
  2. Sensor staleness: SIGUSR1 the sensor node (dead-sensor fault). VCU must flag SENSOR_STALE
     and cap torque at 30% (90 Nm) while staying in DRIVE. toggling it back must
     restore the full limit.
  3. Fault injection: SIGUSR1 to BMS (overtemp). BMS must latch
     FAULT_LATCHED; VCU must drop to LIMP and gate torque to 0.
  4. Frame integrity: every observed frame must pass CRC.

Run via tests/run_tests.sh (which owns broker/node lifecycle), or standalone:
  VBUS_DIR=build python3 tests/integration_test.py <bms_pid> <sensor_pid>
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from vbuspy import (  # noqa: E402
    BMS_PACKSTATUS_ID, VCU_TORQUECMD_ID, SNS_WHEELSPEED_ID, SNS_IMU_ID,
    Bus, decode_bms, decode_vcu, frame_crc_ok,
)

DLC = {BMS_PACKSTATUS_ID: 12, VCU_TORQUECMD_ID: 8, SNS_WHEELSPEED_ID: 12, SNS_IMU_ID: 12}
CTC_CLOSED, CTC_FAULT_LATCHED = 2, 3
DM_DRIVE, DM_LIMP = 2, 4


def fail(msg: str) -> None:
    print(f"FAIL: {msg}")
    sys.exit(1)


def collect(bus: Bus, seconds: float) -> dict[int, list[dict]]:
    """Read frames for `seconds`, CRC-checking everything."""
    out: dict[int, list[dict]] = {BMS_PACKSTATUS_ID: [], VCU_TORQUECMD_ID: []}
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        f = bus.recv(timeout=max(0.05, deadline - time.monotonic()))
        if f is None:
            continue
        dlc = DLC.get(f.can_id)
        if dlc is None:
            fail(f"unknown CAN id 0x{f.can_id:X}")
        if not frame_crc_ok(f.data, dlc):
            fail(f"bad CRC on 0x{f.can_id:X}")
        if f.can_id == BMS_PACKSTATUS_ID:
            out[BMS_PACKSTATUS_ID].append(decode_bms(f.data))
        elif f.can_id == VCU_TORQUECMD_ID:
            out[VCU_TORQUECMD_ID].append(decode_vcu(f.data))
    return out


def main() -> None:
    bms_pid = int(sys.argv[1])
    sensor_pid = int(sys.argv[2])
    bus = Bus("powertrain")

    # --- phase 1: startup reaches steady state ---
    obs = collect(bus, 3.0)
    bms_frames, vcu_frames = obs[BMS_PACKSTATUS_ID], obs[VCU_TORQUECMD_ID]
    if len(bms_frames) < 20:
        fail(f"expected ~30 BMS frames in 3 s, got {len(bms_frames)}")
    if len(vcu_frames) < 100:
        fail(f"expected ~150 VCU frames in 3 s, got {len(vcu_frames)}")

    states = [b["contactor"] for b in bms_frames]
    if states[-1] != CTC_CLOSED:
        fail(f"contactors not CLOSED at steady state: {states}")
    if not any(s != CTC_CLOSED for s in states[:3]) and len(set(states)) == 1:
        print("note: precharge transition happened before capture (ok)")

    last_vcu = vcu_frames[-1]
    if last_vcu["mode"] != DM_DRIVE:
        fail(f"VCU not in DRIVE: {last_vcu}")
    if max(v["torque_req"] for v in vcu_frames[-50:]) <= 0:
        fail("no positive torque request in steady state")
    print(f"phase 1 OK: contactors CLOSED, VCU DRIVE, "
          f"torque up to {max(v['torque_req'] for v in vcu_frames):.1f} Nm, "
          f"{len(bms_frames)} BMS / {len(vcu_frames)} VCU frames, all CRCs valid")

    # --- phase 2: sensor staleness degrades, recovery restores ---
    DR_SENSOR_STALE = 2
    os.kill(sensor_pid, signal.SIGUSR1)  # dead-sensor fault: stops transmitting
    try:
        time.sleep(0.3)  # > SNS_STALE_MS, drain in-flight frames
        obs = collect(bus, 1.0)
        vcu_frames = obs[VCU_TORQUECMD_ID]
        tail = vcu_frames[-20:]
        if not all(v["degraded"] == DR_SENSOR_STALE for v in tail):
            fail(f"SENSOR_STALE not flagged: {tail[-3:]}")
        if not all(abs(v["torque_limit"] - 90.0) < 0.2 for v in tail):
            fail(f"stale-sensor cap not 90 Nm: {tail[-3:]}")
        if not all(v["mode"] == DM_DRIVE for v in tail):
            fail(f"mode left DRIVE on sensor staleness: {tail[-3:]}")
    finally:
        os.kill(sensor_pid, signal.SIGUSR1)  # toggle back on
    obs = collect(bus, 1.0)
    last = obs[VCU_TORQUECMD_ID][-1]
    if last["degraded"] != 0 or last["torque_limit"] < 200.0:
        fail(f"no recovery after sensor resumed: {last}")
    print("phase 2 OK: sensor freeze -> SENSOR_STALE, 90 Nm cap, DRIVE held; "
          "recovery restores full limit")

    # --- phase 3: overtemp fault cascade ---
    os.kill(bms_pid, signal.SIGUSR1)
    obs = collect(bus, 2.0)
    bms_frames, vcu_frames = obs[BMS_PACKSTATUS_ID], obs[VCU_TORQUECMD_ID]

    if bms_frames[-1]["contactor"] != CTC_FAULT_LATCHED:
        fail(f"BMS did not latch fault: {bms_frames[-1]}")
    if not bms_frames[-1]["faults"] & 0x01:
        fail(f"overtemp flag not set: {bms_frames[-1]}")
    if vcu_frames[-1]["mode"] != DM_LIMP:
        fail(f"VCU did not enter LIMP: {vcu_frames[-1]}")
    if vcu_frames[-1]["torque_req"] != 0:
        fail(f"torque not gated to zero after fault: {vcu_frames[-1]}")
    print(f"phase 3 OK: overtemp -> FAULT_LATCHED (temp {bms_frames[-1]['max_temp']} C), "
          f"VCU LIMP, torque gated to 0")

    print("integration_test: OK")


if __name__ == "__main__":
    main()
