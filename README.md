# zonal-ecu-sim

A miniature software-defined-vehicle network: four ECUs (battery, vehicle
controller, sensor node, and a zonal gateway) talking CAN-FD over an emulated
bus, with a DBC-defined message set, UDS (ISO 14229) diagnostics over ISO-TP,
and a Python diagnostic tester + bus analyzer.

Everything runs on a laptop (the bus is a tiny userspace broker modeled on
SocketCAN semantics), but the node code is written like firmware: C11, static
allocation only, cooperative main loops with tick scheduling, rolling counters
and CRC-protected payloads, and graceful degradation when a peer drops off the
bus.

## Architecture

```
 ┌─────────┐   ┌─────────┐   ┌──────────┐        ┌──────────────┐
 │ BMS ECU │   │ VCU ECU │   │ Sensor   │        │ Diagnostic   │
 │  (C)    │   │  (C)    │   │ ECU (C)  │        │ tester (Py)  │
 └────┬────┘   └────┬────┘   └────┬─────┘        └──────┬───────┘
      │ CAN-FD (powertrain bus)   │                     │ UDS over ISO-TP
      └───────────┬───────────────┘                     │
            ┌─────┴──────┐          CAN-FD (diag bus)   │
            │  Zonal     ├─────────────────────────────-┘
            │  Gateway   │   routes frames between buses, enforces
            │  (C)       │   an allowlist, rate-limits diag access
            └────────────┘
```

- **vbus/** — the virtual CAN-FD bus: a Unix-socket frame broker + `vcan_*`
  client library with SocketCAN-like send/recv semantics. (Stream sockets with
  fixed-size framing; macOS has no AF_UNIX seqpacket.)
- **dbc/** — `powertrain.dbc` defines every signal (scaling, ranges, units).
  Node code does NOT hand-roll offsets: `tools/dbcgen.py` generates
  pack/unpack headers from the DBC at build time, with C types sized from
  physical ranges (a raw u8 temp with a -40 offset comes out `int16_t`).
- **nodes/bms/** — simulated pack (SOC integration, IR sag, thermal model),
  contactor state machine (OPEN → PRECHARGE → CLOSED → FAULT_LATCHED) with
  latching overtemp/undervolt faults, 100 ms telemetry. `SIGUSR1` injects a
  thermal-runaway event.
- **nodes/vcu/** — torque arbitration pipeline (pedal → SOC derate → thermal
  derate → degraded caps → contactor gate), drive-mode state machine with
  LIMP entry/recovery, staleness supervision of BMS (350 ms) and sensor
  (100 ms) inputs.
- **nodes/sensor/** — wheel speed + IMU frames at 20 ms driving a canned
  accel/cruise/brake cycle. `SIGUSR1` toggles a dead-sensor fault (stops transmitting).
- **nodes/gateway/** — bridges powertrain and diag buses: telemetry mirrored
  out via a static allowlist, nothing crosses inbound except UDS; token-bucket
  rate limit on the untrusted diag side; UDS server over ISO-TP:
  0x10 sessions (with S3 timeout), 0x3E tester present, 0x22 read-by-DID
  (VIN, SW version, live pack snapshot as a multi-frame response),
  0x19 read DTCs by status mask, 0x14 clear DTCs, 0x27 seed/key security
  access, 0x11 ECU reset gated on extended session + unlock.
- **tools/** — `dbcgen.py` (codegen), `vbuspy.py` (Python bus client +
  decoders), `diag_tester.py` (UDS client: vin/snapshot/dtcs/clear-dtcs/
  unlock, plus a `monitor` bus analyzer with per-ID frame stats).
- **tests/** — C unit tests (DBC roundtrip incl. byte-straddling 12-bit
  signals; bus semantics: no local echo, FIFO order, timeouts) and two
  end-to-end Python suites that boot the real network:
  `integration_test.py` (startup sequence, torque flow, overtemp fault
  cascade, CRC audit of every observed frame) and `uds_test.py` (mirroring,
  multi-frame ISO-TP, DTC lifecycle, security gating + invalid key NRCs,
  rate-limit burst behavior).

## Fault handling demonstrated

- Rolling-counter + CRC-8 (SAE J1850) validation on every frame; the
  integration test CRC-audits all observed traffic.
- Timeout supervision: VCU caps torque at 30% on stale sensor data, drops to
  LIMP (10%) on stale/faulted BMS, and gates torque to zero unless contactors
  are confirmed CLOSED.
- Latching faults: BMS overtemp/undervolt open the contactors permanently
  (until reset); the VCU recovers from staleness but not from latched faults.
- DTCs derived from live fault flags, readable/clearable over UDS.

## Build & run

```bash
make test        # unit + live-network integration + UDS suites
./run.sh         # boot broker + all four ECUs in the foreground

# in another terminal:
VBUS_DIR=build python3 tools/diag_tester.py monitor    # watch the vehicle
VBUS_DIR=build python3 tools/diag_tester.py snapshot   # UDS pack snapshot
VBUS_DIR=build python3 tools/diag_tester.py dtcs
VBUS_DIR=build python3 tools/diag_tester.py unlock     # seed/key + ECU reset
kill -USR1 $(pgrep -f build/bms)                       # inject overtemp
```

No hardware required. Port to real hardware = swap `vbus/` for SocketCAN on a
Linux SBC or an MCU CAN driver; node code is `-Wall -Wextra -Werror` C11 with
no dynamic allocation.
