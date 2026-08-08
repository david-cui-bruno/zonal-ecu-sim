// Shared node helpers: bus connect with retry (broker may start after the
// node) and signal-flag boilerplate.
#ifndef NODE_H
#define NODE_H

#include <signal.h>
#include <stdio.h>
#include <unistd.h>

#include "vbus.h"
#include "tick.h"

static inline int vcan_open_retry(const char *bus, int timeout_ms) {
    uint64_t deadline = now_ms() + (uint64_t)timeout_ms;
    for (;;) {
        int fd = vcan_open(bus);
        if (fd >= 0) return fd;
        if (now_ms() >= deadline) return -1;
        usleep(100 * 1000);
    }
}

#endif
