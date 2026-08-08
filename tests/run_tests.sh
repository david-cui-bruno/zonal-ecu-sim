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

if [ "$fail" = 0 ]; then echo "ALL TESTS PASSED"; else echo "TESTS FAILED"; exit 1; fi
