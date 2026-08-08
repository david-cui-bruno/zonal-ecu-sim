// Sensor ECU: wheel speeds + IMU at 20 ms. The vehicle "drives" a canned
// profile: accelerate, cruise, brake, repeat, with a little per-wheel noise.
// SIGUSR1 toggles a dead-sensor fault: the node stays alive but stops
// transmitting, so the VCU's staleness supervision can be exercised.
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "node.h"
#include "checks.h"
#include "dbc_powertrain.h"

static volatile sig_atomic_t g_run = 1;
static volatile sig_atomic_t g_frozen = 0;

static void on_term(int sig) { (void)sig; g_run = 0; }
static void on_usr1(int sig) { (void)sig; g_frozen = !g_frozen; }

// xorshift PRNG: deterministic, no libc rand state
static uint32_t g_rng = 0x1234567u;
static float frand(void) {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return (float)(g_rng & 0xFFFF) / 65535.0f - 0.5f;
}

int main(void) {
    struct sigaction sa = {0};
    sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    sa.sa_handler = on_usr1;
    sigaction(SIGUSR1, &sa, NULL);

    int bus = vcan_open_retry("powertrain", 5000);
    if (bus < 0) {
        fprintf(stderr, "[sns] no bus\n");
        return 1;
    }
    fprintf(stderr, "[sns] up\n");

    float speed = 0.0f; // km/h
    float accel = 0.0f; // g, longitudinal
    uint64_t t0 = now_ms();
    uint8_t ws_ctr = 0, imu_ctr = 0;
    ticker_t tick;
    ticker_init(&tick, SNS_WHEELSPEED_CYCLE_MS);

    while (g_run) {
        vcan_frame_t f;
        int r = vcan_recv(bus, &f, 5);
        if (r < 0) break;
        uint64_t now = now_ms();
        if (!ticker_due(&tick, now)) continue;
        if (g_frozen) continue; // dead sensor: no frames on the bus

        {
            // 24 s driving cycle: 8 s accel to ~90, 8 s cruise, 8 s brake
            float phase = (float)((now - t0) % 24000u) / 1000.0f;
            if (phase < 8.0f) accel = 0.32f;
            else if (phase < 16.0f) accel = 0.0f;
            else accel = -0.30f;
            speed += accel * 9.81f * 0.02f * 3.6f; // g -> m/s^2 -> km/h per 20 ms
            if (speed < 0) speed = 0;
            if (speed > 130.0f) speed = 130.0f;
        }

        sns_wheelspeed_t ws = {
            .wheelfl = speed + frand() * 0.3f,
            .wheelfr = speed + frand() * 0.3f,
            .wheelrl = speed + frand() * 0.3f,
            .wheelrr = speed + frand() * 0.3f,
            .counter = (uint8_t)(ws_ctr++ & 0x0F),
            .crc = 0,
        };
        vcan_frame_t tx = {0};
        tx.can_id = SNS_WHEELSPEED_ID;
        tx.len = vcan_dlc_round(SNS_WHEELSPEED_DLC);
        tx.flags = 1;
        sns_wheelspeed_pack(tx.data, &ws);
        tx.data[SNS_WHEELSPEED_DLC - 1] =
            frame_crc(tx.data, SNS_WHEELSPEED_DLC, SNS_WHEELSPEED_DLC - 1);
        if (vcan_send(bus, &tx) != 0) break;

        sns_imu_t imu = {
            .accelx = accel + frand() * 0.01f,
            .accely = frand() * 0.02f,
            .accelz = 1.0f + frand() * 0.01f,
            .yawrate = frand() * 0.5f,
            .counter = (uint8_t)(imu_ctr++ & 0x0F),
            .crc = 0,
        };
        memset(&tx, 0, sizeof tx);
        tx.can_id = SNS_IMU_ID;
        tx.len = vcan_dlc_round(SNS_IMU_DLC);
        tx.flags = 1;
        sns_imu_pack(tx.data, &imu);
        tx.data[SNS_IMU_DLC - 1] =
            frame_crc(tx.data, SNS_IMU_DLC, SNS_IMU_DLC - 1);
        if (vcan_send(bus, &tx) != 0) break;
    }
    vcan_close(bus);
    return 0;
}
