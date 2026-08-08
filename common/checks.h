// Frame integrity helpers shared by all nodes: CRC-8 (SAE J1850) over the
// payload with the CRC byte zeroed, and 4-bit rolling-counter validation.
// Real ECUs do exactly this (AUTOSAR E2E profile 1 style, simplified).
#ifndef CHECKS_H
#define CHECKS_H

#include <stdint.h>
#include <stddef.h>

static inline uint8_t crc8_j1850(const uint8_t *d, size_t n) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++)
            crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x1D : (crc << 1));
    }
    return (uint8_t)(crc ^ 0xFF);
}

// Compute the frame CRC: CRC byte position is zeroed first.
static inline uint8_t frame_crc(uint8_t *payload, size_t dlc, size_t crc_byte) {
    uint8_t saved = payload[crc_byte];
    payload[crc_byte] = 0;
    uint8_t c = crc8_j1850(payload, dlc);
    payload[crc_byte] = saved;
    return c;
}

// Rolling counter tracker. Tolerates the first frame (no history) and
// counts consecutive misses so callers can escalate to "stale/faulted".
typedef struct {
    uint8_t last;
    uint8_t seen_any;
    uint16_t miss_streak;
} rolling_ctr_t;

// Returns 1 if counter advanced by exactly 1 (mod 16), else 0.
static inline int rolling_ctr_check(rolling_ctr_t *rc, uint8_t ctr) {
    int ok = 1;
    if (rc->seen_any && ctr != ((rc->last + 1) & 0x0F)) ok = 0;
    rc->last = ctr;
    rc->seen_any = 1;
    if (ok) rc->miss_streak = 0;
    else if (rc->miss_streak < UINT16_MAX) rc->miss_streak++;
    return ok;
}

#endif
