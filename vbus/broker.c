// Broker: a userspace stand-in for a CAN-FD bus. One Unix socket per bus;
// every frame from one client is fanned out to all others (a real bus is a
// broadcast medium). Arbitration/priority is approximated by FIFO service
// order, which is fine at our loads (<< bus saturation).
//
// Transport: SOCK_STREAM with fixed-size frames. macOS has no AF_UNIX
// SOCK_SEQPACKET, so message boundaries are recovered by fixed-length
// reassembly (every datagram is exactly sizeof(vcan_frame_t)).
//
// Fan-out is NON-BLOCKING with a per-client output queue. A slow client
// must never wedge the bus (head-of-line blocking); when its queue
// overruns, new frames for it are dropped, which mirrors a real CAN
// controller's receive-overrun behavior.
//
// Usage: vbus_broker <bus_name> [...]   e.g. vbus_broker powertrain diag
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "vbus.h"

#define MAX_CLIENTS 16
#define MAX_BUSES 4
// Output queue per client: 2048 frames (~144 KB). A diagnostic tool that
// sleeps a few seconds under full telemetry load stays connected.
#define OUTQ_CAP (2048 * sizeof(vcan_frame_t))

typedef struct {
    int fd;                          // -1 = free slot
    size_t off;                      // bytes of the current inbound frame
    uint8_t buf[sizeof(vcan_frame_t)];
    uint8_t outq[OUTQ_CAP];          // pending outbound bytes
    size_t oq_len;
    unsigned long dropped;           // frames dropped on overrun
} client_t;

typedef struct {
    char name[32];
    int listen_fd;
    client_t clients[MAX_CLIENTS];
} bus_t;

static bus_t g_buses[MAX_BUSES];
static int g_nbuses = 0;

static void sock_path(const char *bus, char *out, size_t n) {
    const char *dir = getenv("VBUS_DIR");
    snprintf(out, n, "%s/vbus-%s.sock", dir ? dir : "/tmp", bus);
}

static int bus_open(bus_t *b, const char *name) {
    snprintf(b->name, sizeof b->name, "%s", name);
    for (int i = 0; i < MAX_CLIENTS; i++) b->clients[i].fd = -1;

    struct sockaddr_un addr;
    memset(&addr, 0, sizeof addr);
    addr.sun_family = AF_UNIX;
    sock_path(name, addr.sun_path, sizeof addr.sun_path);
    unlink(addr.sun_path);

    b->listen_fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (b->listen_fd < 0) return -1;
    if (bind(b->listen_fd, (struct sockaddr *)&addr, sizeof addr) < 0) return -1;
    if (listen(b->listen_fd, MAX_CLIENTS) < 0) return -1;
    fprintf(stderr, "[vbus] %s up at %s\n", name, addr.sun_path);
    return 0;
}

static void client_drop(bus_t *b, int c) {
    close(b->clients[c].fd);
    b->clients[c].fd = -1;
    b->clients[c].oq_len = 0;
}

// Try to flush a client's output queue (socket is non-blocking).
static void client_flush(bus_t *b, int c) {
    client_t *cl = &b->clients[c];
    while (cl->oq_len > 0) {
        ssize_t w = send(cl->fd, cl->outq, cl->oq_len, MSG_NOSIGNAL);
        if (w > 0) {
            cl->oq_len -= (size_t)w;
            memmove(cl->outq, cl->outq + w, cl->oq_len);
            continue;
        }
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
        if (w < 0 && errno == EINTR) continue;
        client_drop(b, c); // peer gone
        return;
    }
}

// Queue one frame for a client; drop it on overrun (never block the bus).
static void client_enqueue(bus_t *b, int c, const uint8_t *p, size_t n) {
    client_t *cl = &b->clients[c];
    if (cl->oq_len + n > OUTQ_CAP) {
        cl->dropped++;
        if ((cl->dropped & (cl->dropped - 1)) == 0) // log at powers of 2
            fprintf(stderr, "[vbus] %s client %d overrun: %lu frames dropped\n",
                    b->name, c, cl->dropped);
        return;
    }
    memcpy(cl->outq + cl->oq_len, p, n);
    cl->oq_len += n;
    client_flush(b, c);
}

int main(int argc, char **argv) {
    signal(SIGPIPE, SIG_IGN);
    if (argc < 2) {
        fprintf(stderr, "usage: %s <bus_name> [...]\n", argv[0]);
        return 2;
    }
    g_nbuses = argc - 1;
    if (g_nbuses > MAX_BUSES) g_nbuses = MAX_BUSES;
    for (int i = 0; i < g_nbuses; i++)
        if (bus_open(&g_buses[i], argv[i + 1]) != 0) {
            perror("bus_open");
            return 1;
        }

    for (;;) {
        fd_set rd, wr;
        FD_ZERO(&rd);
        FD_ZERO(&wr);
        int maxfd = 0;
        for (int i = 0; i < g_nbuses; i++) {
            bus_t *b = &g_buses[i];
            FD_SET(b->listen_fd, &rd);
            if (b->listen_fd > maxfd) maxfd = b->listen_fd;
            for (int c = 0; c < MAX_CLIENTS; c++) {
                client_t *cl = &b->clients[c];
                if (cl->fd < 0) continue;
                FD_SET(cl->fd, &rd);
                if (cl->oq_len > 0) FD_SET(cl->fd, &wr);
                if (cl->fd > maxfd) maxfd = cl->fd;
            }
        }
        if (select(maxfd + 1, &rd, &wr, NULL, NULL) < 0) {
            if (errno == EINTR) continue;
            perror("select");
            return 1;
        }
        for (int i = 0; i < g_nbuses; i++) {
            bus_t *b = &g_buses[i];
            if (FD_ISSET(b->listen_fd, &rd)) {
                int fd = accept(b->listen_fd, NULL, NULL);
                if (fd >= 0) {
                    int slot = -1;
                    for (int c = 0; c < MAX_CLIENTS; c++)
                        if (b->clients[c].fd < 0) { slot = c; break; }
                    if (slot < 0) close(fd);
                    else {
                        fcntl(fd, F_SETFL, O_NONBLOCK);
                        b->clients[slot].fd = fd;
                        b->clients[slot].off = 0;
                        b->clients[slot].oq_len = 0;
                        b->clients[slot].dropped = 0;
                    }
                }
            }
            for (int c = 0; c < MAX_CLIENTS; c++) {
                client_t *cl = &b->clients[c];
                if (cl->fd < 0) continue;
                if (FD_ISSET(cl->fd, &wr)) client_flush(b, c);
                if (cl->fd < 0 || !FD_ISSET(cl->fd, &rd)) continue;
                ssize_t n = recv(cl->fd, cl->buf + cl->off,
                                 sizeof cl->buf - cl->off, 0);
                if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
                               errno != EINTR)) {
                    client_drop(b, c); // client left the bus
                    continue;
                }
                if (n <= 0) continue;
                cl->off += (size_t)n;
                if (cl->off < sizeof cl->buf) continue; // frame incomplete
                cl->off = 0;
                for (int o = 0; o < MAX_CLIENTS; o++) { // fan out to peers
                    if (o == c || b->clients[o].fd < 0) continue;
                    client_enqueue(b, o, cl->buf, sizeof cl->buf);
                }
            }
        }
    }
}
