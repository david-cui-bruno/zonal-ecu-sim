// Cooperative tick scheduler for node main loops. Firmware style: no
// threads, no heap; the loop polls the bus with a short timeout and runs
// periodic jobs when their deadline passes.
#ifndef TICK_H
#define TICK_H

#include <stdint.h>
#include <time.h>

static inline uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

typedef struct {
    uint64_t next_ms;
    uint32_t period_ms;
} ticker_t;

static inline void ticker_init(ticker_t *t, uint32_t period_ms) {
    t->period_ms = period_ms;
    t->next_ms = now_ms() + period_ms;
}

// Returns 1 when the period elapsed (and schedules the next tick without
// drift accumulation).
static inline int ticker_due(ticker_t *t, uint64_t now) {
    if (now < t->next_ms) return 0;
    t->next_ms += t->period_ms;
    if (t->next_ms <= now) t->next_ms = now + t->period_ms; // fell behind
    return 1;
}

#endif
