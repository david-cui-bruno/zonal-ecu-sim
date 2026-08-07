// Virtual CAN-FD bus: shared header for the broker and node client library.
// Frame model mirrors SocketCAN's canfd_frame closely enough that porting a
// node to real SocketCAN is a driver swap, not a rewrite.
#ifndef VBUS_H
#define VBUS_H

#include <stdint.h>
#include <stddef.h>

// CAN-FD payload sizes: 0..8, 12, 16, 20, 24, 32, 48, 64
#define VCAN_MAX_DLEN 64

typedef struct {
    uint32_t can_id;   // 11-bit standard ID (we don't use extended IDs)
    uint8_t  len;      // payload length in bytes (valid CAN-FD DLC size)
    uint8_t  flags;    // reserved (bit0 = FD frame, always set here)
    uint8_t  _pad[2];
    uint8_t  data[VCAN_MAX_DLEN];
} vcan_frame_t;

// Client API (blocking; the broker fans every frame out to all other clients,
// like a bus: every node sees every frame except its own).
// bus_name selects the broker socket: "powertrain" or "diag".
int  vcan_open(const char *bus_name);          // returns fd, or -1
int  vcan_send(int fd, const vcan_frame_t *f); // 0 ok, -1 error
// Receive with timeout. Returns 1 = frame, 0 = timeout, -1 = bus gone.
int  vcan_recv(int fd, vcan_frame_t *f, int timeout_ms);
void vcan_close(int fd);

// Valid CAN-FD DLC step (round a payload length up to a legal frame size).
uint8_t vcan_dlc_round(uint8_t n);

#endif
