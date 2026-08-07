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

- **vbus/** — the virtual CAN-FD bus: a Unix-socket frame broker + `vcan_*` client
  library with SocketCAN-like `read_frame`/`write_frame` semantics.
- **dbc/** — `powertrain.dbc` defines every signal (scaling, ranges, units).
  Node code does NOT hand-roll offsets: `tools/dbcgen.py` generates
  pack/unpack headers from the DBC at build time.
- **nodes/bms/** — cell voltages/temps (simulated pack), SOC estimate,
  contactor state machine with fault latching, 100 ms telemetry.
- **nodes/vcu/** — torque request arbitration, drive-mode state machine,
  degraded-mode logic when BMS or sensor data goes stale.
- **nodes/sensor/** — wheel speed + IMU frames at 20 ms.
- **nodes/gateway/** — two buses, static routing table, UDS server
  (0x10 session control, 0x22 read-by-DID, 0x27 seed/key security access,
  0x19 read DTCs, 0x2E write-by-DID), ISO-TP segmentation.
- **tester/** — Python UDS client + `busmon` (load %, per-ID Hz, stale detect).
- **tests/** — unit tests (Unity) for CRC/counter/ISO-TP/state machines,
  plus an end-to-end pytest that boots the whole network and injects faults.

## Fault handling demonstrated

- Rolling-counter + CRC8 validation on every safety-relevant frame.
- Timeout supervision: VCU derates torque to 50% on stale sensor data,
  opens contactors via BMS request on lost BMS heartbeat.
- Bus-off recovery with exponential backoff.
- DTCs latched with freeze-frame data, readable/clearable over UDS.

## Build & run

```bash
make            # builds bus broker, all four nodes, runs unit tests
make network    # boots broker + 4 nodes, prints supervised status
make demo       # network + scripted fault injection + busmon capture
pytest tester/  # end-to-end: UDS session, DTC read, node-drop degradation
```

No hardware required. Port to real hardware = swap `vbus/` for SocketCAN on a
Linux SBC or an MCU CAN driver; node code is `-Wall -Wextra -Werror` C11 with
no dynamic allocation after init.
