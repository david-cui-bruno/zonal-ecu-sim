// VCU ECU: torque arbitration + drive-mode state machine + degraded-mode
// logic. Consumes BMS pack status (100 ms) and sensor wheel speed (20 ms),
// validates CRC + rolling counters, and derates or drops to LIMP when
// inputs go stale or the BMS reports trouble.
//
// Torque pipeline per 20 ms tick:
//   driver request (canned pedal profile)
//   -> SOC derate      (linear below 20% SOC)
//   -> overtemp derate (linear 50..60 C)
//   -> degraded caps   (LIMP = 10% of max, stale sensor = 30%)
//   -> contactor gate  (no torque unless BMS contactors CLOSED)
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "node.h"
#include "checks.h"
#include "dbc_powertrain.h"

enum { DM_PARK = 0, DM_NEUTRAL = 1, DM_DRIVE = 2, DM_REVERSE = 3, DM_LIMP = 4 };
enum { DR_NONE = 0, DR_BMS_STALE = 1, DR_SENSOR_STALE = 2, DR_BMS_FAULT = 3,
       DR_OVERTEMP_DERATE = 4 };
enum { CTC_CLOSED = 2 };

#define MAX_TORQUE_NM 300.0f
#define BMS_STALE_MS 350   // 3.5 missed 100 ms frames
#define SNS_STALE_MS 100   // 5 missed 20 ms frames

static volatile sig_atomic_t g_run = 1;
static void on_term(int sig) { (void)sig; g_run = 0; }

int main(void) {
    struct sigaction sa = {0};
    sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);

    int bus = vcan_open_retry("powertrain", 5000);
    if (bus < 0) {
        fprintf(stderr, "[vcu] no bus\n");
        return 1;
    }
    fprintf(stderr, "[vcu] up\n");

    // Latest validated inputs
    bms_packstatus_t bms = {0};
    uint64_t bms_rx_ms = 0;
    rolling_ctr_t bms_ctr = {0};
    sns_wheelspeed_t ws = {0};
    uint64_t ws_rx_ms = 0;
    rolling_ctr_t ws_ctr = {0};

    uint8_t mode = DM_PARK;
    uint8_t tx_ctr = 0;
    uint64_t t0 = now_ms();
    ticker_t tick;
    ticker_init(&tick, VCU_TORQUECMD_CYCLE_MS);

    while (g_run) {
        vcan_frame_t f;
        int r = vcan_recv(bus, &f, 5);
        if (r < 0) break;
        uint64_t now = now_ms();

        if (r == 1) {
            if (f.can_id == BMS_PACKSTATUS_ID && f.len >= BMS_PACKSTATUS_DLC &&
                frame_crc(f.data, BMS_PACKSTATUS_DLC, BMS_PACKSTATUS_DLC - 1) ==
                    f.data[BMS_PACKSTATUS_DLC - 1]) {
                bms_packstatus_t m;
                bms_packstatus_unpack(&m, f.data);
                rolling_ctr_check(&bms_ctr, m.counter);
                bms = m;
                bms_rx_ms = now;
            } else if (f.can_id == SNS_WHEELSPEED_ID && f.len >= SNS_WHEELSPEED_DLC &&
                       frame_crc(f.data, SNS_WHEELSPEED_DLC, SNS_WHEELSPEED_DLC - 1) ==
                           f.data[SNS_WHEELSPEED_DLC - 1]) {
                sns_wheelspeed_t m;
                sns_wheelspeed_unpack(&m, f.data);
                rolling_ctr_check(&ws_ctr, m.counter);
                ws = m;
                ws_rx_ms = now;
            }
        }

        if (!ticker_due(&tick, now)) continue;

        // --- input health ---
        int bms_ok = bms_rx_ms && (now - bms_rx_ms) < BMS_STALE_MS;
        int sns_ok = ws_rx_ms && (now - ws_rx_ms) < SNS_STALE_MS;
        int bms_hard_fault = bms.faultflags & 0x03; // overtemp | undervolt

        // --- drive mode state machine ---
        uint8_t degraded = DR_NONE;
        if (!bms_ok) degraded = DR_BMS_STALE;
        else if (bms_hard_fault) degraded = DR_BMS_FAULT;
        else if (!sns_ok) degraded = DR_SENSOR_STALE;

        switch (mode) {
        case DM_PARK:
            // auto-shift to DRIVE once the pack is live (sim has no shifter)
            if (bms_ok && bms.contactorstate == CTC_CLOSED) mode = DM_DRIVE;
            break;
        case DM_DRIVE:
            if (degraded == DR_BMS_STALE || degraded == DR_BMS_FAULT) mode = DM_LIMP;
            break;
        case DM_LIMP:
            // recover only from staleness; BMS faults latch on the BMS side
            if (degraded == DR_NONE && bms.contactorstate == CTC_CLOSED)
                mode = DM_DRIVE;
            break;
        default:
            break;
        }

        // --- torque arbitration ---
        // canned pedal: sinusoid 0..1 over 10 s, only meaningful in DRIVE
        float pedal = 0.5f + 0.5f * sinf((float)((now - t0) % 10000u) / 10000.0f * 6.2831853f);
        float req = pedal * MAX_TORQUE_NM;
        float limit = MAX_TORQUE_NM;

        if (bms_ok && bms.soc < 20.0f) limit *= bms.soc / 20.0f;           // SOC derate
        if (bms_ok && bms.maxcelltemp > 50) {                               // thermal derate
            float k = 1.0f - (float)(bms.maxcelltemp - 50) / 10.0f;
            if (k < 0) k = 0;
            limit *= k;
            if (degraded == DR_NONE) degraded = DR_OVERTEMP_DERATE;
        }
        if (mode == DM_LIMP) limit = MAX_TORQUE_NM * 0.10f;
        else if (degraded == DR_SENSOR_STALE) limit = MAX_TORQUE_NM * 0.30f;
        if (mode != DM_DRIVE && mode != DM_LIMP) limit = 0;
        if (!bms_ok || bms.contactorstate != CTC_CLOSED) limit = 0;         // gate

        if (req > limit) req = limit;

        vcu_torquecmd_t cmd = {
            .torquereq = req,
            .torquelimit = limit,
            .drivemode = mode,
            .degradedreason = degraded,
            .counter = (uint8_t)(tx_ctr++ & 0x0F),
            .crc = 0,
        };
        vcan_frame_t tx = {0};
        tx.can_id = VCU_TORQUECMD_ID;
        tx.len = vcan_dlc_round(VCU_TORQUECMD_DLC);
        tx.flags = 1;
        vcu_torquecmd_pack(tx.data, &cmd);
        tx.data[VCU_TORQUECMD_DLC - 1] =
            frame_crc(tx.data, VCU_TORQUECMD_DLC, VCU_TORQUECMD_DLC - 1);
        if (vcan_send(bus, &tx) != 0) break;
        (void)ws;
    }
    vcan_close(bus);
    return 0;
}
