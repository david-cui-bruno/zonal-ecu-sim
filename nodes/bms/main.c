// BMS ECU: simulated battery pack + contactor state machine + 100 ms
// telemetry. Firmware conventions: static allocation only, one cooperative
// loop, all peer input validated (CRC + rolling counter) before use.
//
// Fault model:
//   - overtemp  (>60 C)          -> latch, open contactors
//   - undervolt (<3000 mV cell)  -> latch, open contactors
//   - VCU comm loss (counter misses) is reported in FaultFlags but does not
//     open contactors (torque is already untrusted when comms are bad).
// SIGUSR1 injects an overtemp event (thermal runaway drill).
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "node.h"
#include "checks.h"
#include "dbc_powertrain.h"

enum { CTC_OPEN = 0, CTC_PRECHARGE = 1, CTC_CLOSED = 2, CTC_FAULT_LATCHED = 3 };
enum { FF_OVERTEMP = 1u << 0, FF_UNDERVOLT = 1u << 1, FF_VCU_COMM = 1u << 2 };

#define PACK_CAPACITY_AS 720000.0f  // 200 Ah in ampere-seconds
#define OVERTEMP_C 60.0f
#define UNDERVOLT_MV 3000
#define BOOT_DELAY_MS 300
#define PRECHARGE_MS 500
#define VCU_STALE_MS 300

static volatile sig_atomic_t g_run = 1;
static volatile sig_atomic_t g_inject_overtemp = 0;

static void on_term(int sig) { (void)sig; g_run = 0; }
static void on_usr1(int sig) { (void)sig; g_inject_overtemp = 1; }

int main(void) {
    struct sigaction sa = {0};
    sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    sa.sa_handler = on_usr1;
    sigaction(SIGUSR1, &sa, NULL);

    int bus = vcan_open_retry("powertrain", 5000);
    if (bus < 0) {
        fprintf(stderr, "[bms] no bus\n");
        return 1;
    }
    fprintf(stderr, "[bms] up\n");

    // Pack state
    float soc = 80.0f;        // %
    float temp_c = 25.0f;     // hottest cell
    float current_a = 0.0f;   // + = discharge
    uint8_t contactor = CTC_OPEN;
    uint8_t fault_flags = 0;

    // Torque command input (drives the electrical load model)
    float torque_nm = 0.0f;
    uint64_t last_vcu_ms = 0;
    rolling_ctr_t vcu_ctr = {0};

    uint64_t boot_ms = now_ms();
    uint64_t precharge_t0 = 0;
    uint64_t last_phys = boot_ms;
    uint8_t tx_ctr = 0;
    ticker_t tx_tick;
    ticker_init(&tx_tick, BMS_PACKSTATUS_CYCLE_MS);

    while (g_run) {
        vcan_frame_t f;
        int r = vcan_recv(bus, &f, 5);
        if (r < 0) break; // bus gone
        uint64_t now = now_ms();

        if (r == 1 && f.can_id == VCU_TORQUECMD_ID && f.len >= VCU_TORQUECMD_DLC) {
            if (frame_crc(f.data, VCU_TORQUECMD_DLC, VCU_TORQUECMD_DLC - 1) ==
                f.data[VCU_TORQUECMD_DLC - 1]) {
                vcu_torquecmd_t cmd;
                vcu_torquecmd_unpack(&cmd, f.data);
                if (!rolling_ctr_check(&vcu_ctr, cmd.counter) &&
                    vcu_ctr.miss_streak >= 10)
                    fault_flags |= FF_VCU_COMM;
                torque_nm = cmd.torquereq;
                last_vcu_ms = now;
            }
        }

        // --- physics (every loop, dt-based) ---
        float dt = (float)(now - last_phys) / 1000.0f;
        last_phys = now;
        int torque_fresh = last_vcu_ms && (now - last_vcu_ms) < VCU_STALE_MS;
        float load = (contactor == CTC_CLOSED && torque_fresh) ? torque_nm : 0.0f;
        current_a = load * 0.5f; // crude motor model: 0.5 A per Nm
        soc -= current_a * dt / PACK_CAPACITY_AS * 100.0f;
        if (soc < 0) soc = 0;
        if (soc > 100) soc = 100;
        // heating from |I|, Newtonian cooling toward 25 C ambient
        temp_c += (fabsf(current_a) * 0.004f - (temp_c - 25.0f) * 0.02f) * dt;
        if (g_inject_overtemp) temp_c = 75.0f;

        // cell voltage model: SOC slope + IR sag under load
        int min_mv = (int)(3700.0f - (100.0f - soc) * 5.0f - current_a * 0.8f);
        int max_mv = min_mv + 40;

        // --- fault detection (latching) ---
        if (temp_c > OVERTEMP_C) fault_flags |= FF_OVERTEMP;
        if (min_mv < UNDERVOLT_MV) fault_flags |= FF_UNDERVOLT;

        // --- contactor state machine ---
        uint8_t hard_fault = fault_flags & (FF_OVERTEMP | FF_UNDERVOLT);
        switch (contactor) {
        case CTC_OPEN:
            if (!hard_fault && now - boot_ms > BOOT_DELAY_MS) {
                contactor = CTC_PRECHARGE;
                precharge_t0 = now;
            }
            break;
        case CTC_PRECHARGE:
            if (hard_fault) contactor = CTC_FAULT_LATCHED;
            else if (now - precharge_t0 > PRECHARGE_MS) contactor = CTC_CLOSED;
            break;
        case CTC_CLOSED:
            if (hard_fault) contactor = CTC_FAULT_LATCHED; // latch: stays until reset
            break;
        case CTC_FAULT_LATCHED:
        default:
            break;
        }

        // --- 100 ms telemetry ---
        if (ticker_due(&tx_tick, now)) {
            bms_packstatus_t m = {
                .packvoltage = (float)min_mv / 1000.0f * 96.0f, // 96S pack
                .packcurrent = current_a,
                .soc = soc,
                .maxcelltemp = (int16_t)temp_c,
                .mincellmv = (uint16_t)min_mv,
                .maxcellmv = (uint16_t)max_mv,
                .contactorstate = contactor,
                .faultflags = fault_flags,
                .counter = (uint8_t)(tx_ctr++ & 0x0F),
                .crc = 0,
            };
            vcan_frame_t tx = {0};
            tx.can_id = BMS_PACKSTATUS_ID;
            tx.len = vcan_dlc_round(BMS_PACKSTATUS_DLC);
            tx.flags = 1;
            bms_packstatus_pack(tx.data, &m);
            tx.data[BMS_PACKSTATUS_DLC - 1] =
                frame_crc(tx.data, BMS_PACKSTATUS_DLC, BMS_PACKSTATUS_DLC - 1);
            if (vcan_send(bus, &tx) != 0) break;
        }
    }
    vcan_close(bus);
    return 0;
}
