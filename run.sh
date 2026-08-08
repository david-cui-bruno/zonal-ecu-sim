#!/bin/bash
# Launch the whole vehicle network in the foreground: broker, 4 ECUs.
# Ctrl-C tears everything down. Then in another terminal:
#   VBUS_DIR=build python3 tools/diag_tester.py monitor
#   VBUS_DIR=build python3 tools/diag_tester.py snapshot
#   kill -USR1 $(pgrep -f build/bms)     # inject overtemp
set -u
cd "$(dirname "$0")"
make -s all
export VBUS_DIR=build

pids=()
cleanup() { kill "${pids[@]}" 2>&1 | true; }
trap cleanup EXIT INT TERM

./build/vbus_broker powertrain diag & pids+=($!)
sleep 0.2
./build/bms & pids+=($!)
./build/vcu & pids+=($!)
./build/sensor & pids+=($!)
./build/gateway & pids+=($!)

echo "network up: broker + bms + vcu + sensor + gateway (Ctrl-C to stop)"
wait
