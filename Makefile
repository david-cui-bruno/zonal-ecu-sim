# zonal-ecu-sim build
CC      := cc
CFLAGS  := -std=c11 -Wall -Wextra -Werror -O2 -Ivbus -Icommon -Ibuild/gen
BUILD   := build

BINS := $(BUILD)/vbus_broker $(BUILD)/test_vbus

.PHONY: all clean test
all: $(BINS)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/vbus_broker: vbus/broker.c vbus/vbus.h | $(BUILD)
	$(CC) $(CFLAGS) -o $@ vbus/broker.c

$(BUILD)/vbus.o: vbus/vbus.c vbus/vbus.h | $(BUILD)
	$(CC) $(CFLAGS) -c -o $@ vbus/vbus.c

$(BUILD)/test_vbus: tests/test_vbus.c $(BUILD)/vbus.o | $(BUILD)
	$(CC) $(CFLAGS) -o $@ tests/test_vbus.c $(BUILD)/vbus.o

test: all
	./tests/run_tests.sh

clean:
	rm -rf $(BUILD)
