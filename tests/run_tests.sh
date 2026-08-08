#!/bin/bash
# Run all zonal-ecu-sim tests. Starts a fresh broker per suite.
set -u
cd "$(dirname "$0")/.."
export VBUS_DIR=build
fail=0

start_broker() {
    ./build/vbus_broker "$@" 2> build/broker.log &
    BROKER_PID=$!
    sleep 0.3
}
stop_broker() {
    kill "$BROKER_PID" 2> build/kill.log
    wait "$BROKER_PID" 2> build/kill.log
}

echo "== test_dbc =="
if ./build/test_dbc; then :; else fail=1; fi

echo "== test_vbus =="
start_broker powertrain
if ./build/test_vbus; then :; else fail=1; fi
stop_broker

echo "== integration_test =="
start_broker powertrain diag
./build/bms  2> build/bms.log &
BMS_PID=$!
./build/vcu  2> build/vcu.log &
VCU_PID=$!
./build/sensor 2> build/sensor.log &
SNS_PID=$!
./build/gateway 2> build/gateway.log &
GW_PID=$!
sleep 0.3
if python3 tests/integration_test.py "$BMS_PID" "$SNS_PID"; then :; else fail=1; fi
kill "$BMS_PID" "$VCU_PID" "$SNS_PID" "$GW_PID" 2> build/kill.log
wait "$BMS_PID" "$VCU_PID" "$SNS_PID" "$GW_PID" 2> build/kill.log
stop_broker

echo "== uds_test =="
start_broker powertrain diag
./build/bms  2> build/bms.log &
BMS_PID=$!
./build/vcu  2> build/vcu.log &
VCU_PID=$!
./build/sensor 2> build/sensor.log &
SNS_PID=$!
./build/gateway 2> build/gateway.log &
GW_PID=$!
sleep 1.2  # wait for contactors CLOSED so the snapshot check is deterministic
if python3 tests/uds_test.py "$BMS_PID"; then :; else fail=1; fi
kill "$BMS_PID" "$VCU_PID" "$SNS_PID" "$GW_PID" 2> build/kill.log
wait "$BMS_PID" "$VCU_PID" "$SNS_PID" "$GW_PID" 2> build/kill.log
stop_broker

if [ "$fail" = 0 ]; then echo "ALL TESTS PASSED"; else echo "TESTS FAILED"; exit 1; fi
