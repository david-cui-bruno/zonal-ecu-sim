// vbus client library: SocketCAN-flavored open/send/recv over the userspace
// broker. Stream transport with fixed-size frames (see broker.c for why).
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "vbus.h"

static const uint8_t k_dlc_sizes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

uint8_t vcan_dlc_round(uint8_t n) {
    for (size_t i = 0; i < sizeof k_dlc_sizes; i++)
        if (k_dlc_sizes[i] >= n) return k_dlc_sizes[i];
    return VCAN_MAX_DLEN;
}

int vcan_open(const char *bus_name) {
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof addr);
    addr.sun_family = AF_UNIX;
    const char *dir = getenv("VBUS_DIR");
    snprintf(addr.sun_path, sizeof addr.sun_path, "%s/vbus-%s.sock",
             dir ? dir : "/tmp", bus_name);

    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    if (connect(fd, (struct sockaddr *)&addr, sizeof addr) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

int vcan_send(int fd, const vcan_frame_t *f) {
    const uint8_t *p = (const uint8_t *)f;
    size_t off = 0;
    while (off < sizeof *f) {
        ssize_t w = send(fd, p + off, sizeof *f - off, MSG_NOSIGNAL);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) continue;
            return -1;
        }
        off += (size_t)w;
    }
    return 0;
}

int vcan_recv(int fd, vcan_frame_t *f, int timeout_ms) {
    uint8_t *p = (uint8_t *)f;
    size_t off = 0;
    while (off < sizeof *f) {
        if (off == 0 && timeout_ms >= 0) { // timeout applies to frame start
            fd_set rd;
            FD_ZERO(&rd);
            FD_SET(fd, &rd);
            struct timeval tv = {timeout_ms / 1000, (timeout_ms % 1000) * 1000};
            int r = select(fd + 1, &rd, NULL, NULL, &tv);
            if (r == 0) return 0;
            if (r < 0) {
                if (errno == EINTR) continue;
                return -1;
            }
        }
        ssize_t n = recv(fd, p + off, sizeof *f - off, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            return -1; // bus gone
        }
        off += (size_t)n;
    }
    return 1;
}

void vcan_close(int fd) { close(fd); }
