// Loopback test for the vbus broker + client library.
// Spawns nothing itself: tests/run_tests.sh starts the broker first.
// Two clients on one bus: A sends, B must receive; A must NOT see its own
// frame; recv timeout must fire when the bus is quiet.
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "vbus.h"

int main(void) {
    int a = vcan_open("powertrain");
    int b = vcan_open("powertrain");
    assert(a >= 0 && b >= 0);

    // DLC rounding follows CAN-FD legal sizes
    assert(vcan_dlc_round(0) == 0);
    assert(vcan_dlc_round(8) == 8);
    assert(vcan_dlc_round(9) == 12);
    assert(vcan_dlc_round(13) == 16);
    assert(vcan_dlc_round(33) == 48);
    assert(vcan_dlc_round(64) == 64);

    vcan_frame_t tx = {0};
    tx.can_id = 0x101;
    tx.len = 16;
    tx.flags = 1;
    for (int i = 0; i < tx.len; i++) tx.data[i] = (uint8_t)(i * 3);
    assert(vcan_send(a, &tx) == 0);

    vcan_frame_t rx = {0};
    int r = vcan_recv(b, &rx, 1000);
    assert(r == 1);
    assert(rx.can_id == 0x101);
    assert(rx.len == 16);
    assert(memcmp(rx.data, tx.data, 16) == 0);

    // sender must not hear its own frame (bus semantics: no local echo here)
    r = vcan_recv(a, &rx, 200);
    assert(r == 0 && "sender saw its own frame");

    // quiet bus -> timeout
    r = vcan_recv(b, &rx, 100);
    assert(r == 0);

    // burst: 100 frames in order (FIFO service)
    for (int i = 0; i < 100; i++) {
        tx.can_id = 0x200 + (uint32_t)i;
        tx.len = 8;
        memcpy(tx.data, &i, sizeof i);
        assert(vcan_send(a, &tx) == 0);
    }
    for (int i = 0; i < 100; i++) {
        r = vcan_recv(b, &rx, 1000);
        assert(r == 1);
        assert(rx.can_id == 0x200 + (uint32_t)i);
    }

    vcan_close(a);
    vcan_close(b);
    printf("test_vbus: OK\n");
    return 0;
}
