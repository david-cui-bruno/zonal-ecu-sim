// Zonal gateway: bridges the powertrain and diag buses.
//   - Routing: static allowlist. Telemetry IDs (BMS/VCU/SNS) are mirrored
//     powertrain -> diag so the tester/analyzer can observe the vehicle.
//     Nothing is mirrored diag -> powertrain except ISO-TP frames addressed
//     to the gateway's UDS server (the diag bus is untrusted).
//   - Rate limiting: token bucket on diag-side input; a chatty or malicious
//     tester cannot flood the powertrain side.
//   - UDS server (ISO 14229 subset) over ISO-TP (ISO 15765-2):
//       0x10 DiagnosticSessionControl (default/extended)
//       0x22 ReadDataByIdentifier     (VIN, SW version, live pack snapshot)
//       0x19 ReadDTCInformation       (subfn 0x02: report DTCs by mask)
//       0x14 ClearDiagnosticInformation
//       0x27 SecurityAccess           (seed/key, XOR-with-secret toy algo)
//       0x11 ECUReset                 (extended session + unlocked only)
//     DTCs are derived live from BMS fault flags heard on the powertrain bus.
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "node.h"
#include "checks.h"
#include "dbc_powertrain.h"

// --- diag addressing (11-bit IDs on the diag bus) ---
#define UDS_REQ_ID  0x7E0  // tester -> gateway
#define UDS_RESP_ID 0x7E8  // gateway -> tester

// --- routing allowlist: powertrain -> diag mirror ---
static const uint32_t k_mirror_ids[] = {
    BMS_PACKSTATUS_ID, VCU_TORQUECMD_ID, SNS_WHEELSPEED_ID, SNS_IMU_ID,
};

// --- rate limit: diag input tokens ---
#define DIAG_BUCKET_CAP 20
#define DIAG_TOKENS_PER_SEC 50

// --- UDS session/security state ---
enum { SESS_DEFAULT = 1, SESS_EXTENDED = 3 };
#define SECURITY_SECRET 0xC0FFEE42u
#define S3_TIMEOUT_MS 5000  // extended session expires without tester presence

// --- ISO-TP reassembly (single in-flight transfer, static buffers) ---
#define ISOTP_MAX 512
typedef struct {
    uint8_t buf[ISOTP_MAX];
    uint16_t total;
    uint16_t got;
    uint8_t next_sn;
    uint8_t active;
} isotp_rx_t;

static volatile sig_atomic_t g_run = 1;
static void on_term(int sig) { (void)sig; g_run = 0; }

// Latest vehicle state heard on the powertrain bus (for DIDs + DTCs)
static bms_packstatus_t g_bms;
static uint64_t g_bms_rx_ms;
static vcu_torquecmd_t g_vcu;

// DTC store: 3-byte DTC + status. Derived from BMS fault flags, latched
// here until cleared via UDS 0x14.
typedef struct {
    uint32_t dtc;     // 3-byte code
    uint8_t active;   // currently present
    uint8_t stored;   // seen at least once since last clear
} dtc_t;
static dtc_t g_dtcs[] = {
    {0x0A9B00, 0, 0}, // P0A9B battery overtemperature
    {0x0A7F00, 0, 0}, // P0A7F pack undervoltage
    {0x0C0100, 0, 0}, // U0C01 VCU comm loss (as seen by BMS)
};
#define NDTC (sizeof g_dtcs / sizeof g_dtcs[0])

static void dtcs_update_from_bms(uint8_t faults) {
    for (unsigned i = 0; i < NDTC; i++) {
        g_dtcs[i].active = (faults >> i) & 1;
        if (g_dtcs[i].active) g_dtcs[i].stored = 1;
    }
}

// --- ISO-TP send: SF if it fits, else FF + CFs (no flow control waits;
// our tester always sends FC.CTS immediately and the bus is lossless) ---
static void isotp_send(int diag, const uint8_t *p, uint16_t n) {
    vcan_frame_t f = {0};
    f.can_id = UDS_RESP_ID;
    f.flags = 1;
    if (n <= 7) {
        f.data[0] = (uint8_t)n; // SF
        memcpy(f.data + 1, p, n);
        f.len = 8;
        vcan_send(diag, &f);
        return;
    }
    f.data[0] = (uint8_t)(0x10 | (n >> 8)); // FF
    f.data[1] = (uint8_t)(n & 0xFF);
    memcpy(f.data + 2, p, 6);
    f.len = 8;
    vcan_send(diag, &f);
    uint16_t off = 6;
    uint8_t sn = 1;
    while (off < n) {
        memset(&f, 0, sizeof f);
        f.can_id = UDS_RESP_ID;
        f.flags = 1;
        f.data[0] = (uint8_t)(0x20 | (sn & 0x0F));
        uint16_t chunk = (uint16_t)((n - off) > 7 ? 7 : (n - off));
        memcpy(f.data + 1, p + off, chunk);
        f.len = 8;
        vcan_send(diag, &f);
        off = (uint16_t)(off + chunk);
        sn++;
    }
}

static void neg_resp(int diag, uint8_t sid, uint8_t nrc) {
    uint8_t r[3] = {0x7F, sid, nrc};
    isotp_send(diag, r, 3);
}

// --- UDS request dispatch ---
typedef struct {
    uint8_t session;
    uint8_t unlocked;
    uint32_t seed;
    uint8_t seed_pending;
    uint64_t last_activity_ms;
} uds_state_t;

static void uds_handle(int diag, uds_state_t *st, const uint8_t *req, uint16_t n) {
    if (n == 0) return;
    uint8_t sid = req[0];
    st->last_activity_ms = now_ms();
    switch (sid) {
    case 0x10: { // DiagnosticSessionControl
        if (n < 2) { neg_resp(diag, sid, 0x13); return; }
        uint8_t sub = req[1] & 0x7F;
        if (sub != SESS_DEFAULT && sub != SESS_EXTENDED) {
            neg_resp(diag, sid, 0x12);
            return;
        }
        st->session = sub;
        if (sub == SESS_DEFAULT) st->unlocked = 0;
        uint8_t r[6] = {0x50, sub, 0x00, 0x32, 0x01, 0xF4}; // P2/P2* timings
        isotp_send(diag, r, 6);
        break;
    }
    case 0x3E: { // TesterPresent
        if (n < 2) { neg_resp(diag, sid, 0x13); return; }
        uint8_t r[2] = {0x7E, (uint8_t)(req[1] & 0x7F)};
        if (!(req[1] & 0x80)) isotp_send(diag, r, 2);
        break;
    }
    case 0x22: { // ReadDataByIdentifier
        if (n < 3) { neg_resp(diag, sid, 0x13); return; }
        uint16_t did = (uint16_t)((req[1] << 8) | req[2]);
        uint8_t r[64];
        r[0] = 0x62;
        r[1] = req[1];
        r[2] = req[2];
        if (did == 0xF190) { // VIN
            const char *vin = "ZES2026SIMULATED1";
            memcpy(r + 3, vin, 17);
            isotp_send(diag, r, 3 + 17);
        } else if (did == 0xF195) { // SW version
            const char *ver = "zes-gw 1.0.0";
            memcpy(r + 3, ver, 12);
            isotp_send(diag, r, 3 + 12);
        } else if (did == 0x0101) { // live pack snapshot (raw packed struct)
            uint8_t d[BMS_PACKSTATUS_DLC];
            bms_packstatus_pack(d, &g_bms);
            memcpy(r + 3, d, BMS_PACKSTATUS_DLC);
            isotp_send(diag, r, 3 + BMS_PACKSTATUS_DLC);
        } else {
            neg_resp(diag, sid, 0x31); // requestOutOfRange
        }
        break;
    }
    case 0x19: { // ReadDTCInformation, subfn 0x02 reportDTCByStatusMask
        if (n < 3 || req[1] != 0x02) { neg_resp(diag, sid, 0x12); return; }
        uint8_t mask = req[2];
        uint8_t r[4 + NDTC * 4];
        r[0] = 0x59;
        r[1] = 0x02;
        r[2] = 0x09; // availability mask: testFailed | confirmed
        uint16_t off = 3;
        for (unsigned i = 0; i < NDTC; i++) {
            uint8_t status = (uint8_t)((g_dtcs[i].active ? 0x01 : 0) |
                                       (g_dtcs[i].stored ? 0x08 : 0));
            if (!(status & mask)) continue;
            r[off++] = (uint8_t)(g_dtcs[i].dtc >> 16);
            r[off++] = (uint8_t)(g_dtcs[i].dtc >> 8);
            r[off++] = (uint8_t)(g_dtcs[i].dtc);
            r[off++] = status;
        }
        isotp_send(diag, r, off);
        break;
    }
    case 0x14: { // ClearDiagnosticInformation (groupOfDTC = all supported)
        for (unsigned i = 0; i < NDTC; i++) g_dtcs[i].stored = 0;
        uint8_t r[1] = {0x54};
        isotp_send(diag, r, 1);
        break;
    }
    case 0x27: { // SecurityAccess: 0x01 requestSeed, 0x02 sendKey
        if (n < 2) { neg_resp(diag, sid, 0x13); return; }
        if (st->session != SESS_EXTENDED) { neg_resp(diag, sid, 0x7E); return; }
        if (req[1] == 0x01) {
            st->seed = (uint32_t)now_ms() * 2654435761u; // Knuth hash of time
            st->seed_pending = 1;
            uint8_t r[6] = {0x67, 0x01,
                            (uint8_t)(st->seed >> 24), (uint8_t)(st->seed >> 16),
                            (uint8_t)(st->seed >> 8), (uint8_t)st->seed};
            isotp_send(diag, r, 6);
        } else if (req[1] == 0x02) {
            if (!st->seed_pending || n < 6) { neg_resp(diag, sid, 0x24); return; }
            uint32_t key = ((uint32_t)req[2] << 24) | ((uint32_t)req[3] << 16) |
                           ((uint32_t)req[4] << 8) | req[5];
            st->seed_pending = 0;
            if (key == (st->seed ^ SECURITY_SECRET)) {
                st->unlocked = 1;
                uint8_t r[2] = {0x67, 0x02};
                isotp_send(diag, r, 2);
            } else {
                neg_resp(diag, sid, 0x35); // invalidKey
            }
        } else {
            neg_resp(diag, sid, 0x12);
        }
        break;
    }
    case 0x11: { // ECUReset (hard): gated on extended session + unlocked
        if (st->session != SESS_EXTENDED) { neg_resp(diag, sid, 0x7E); return; }
        if (!st->unlocked) { neg_resp(diag, sid, 0x33); return; }
        uint8_t r[2] = {0x51, 0x01};
        isotp_send(diag, r, 2);
        break;
    }
    default:
        neg_resp(diag, sid, 0x11); // serviceNotSupported
    }
}

int main(void) {
    struct sigaction sa = {0};
    sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);

    int pt = vcan_open_retry("powertrain", 5000);
    int dg = vcan_open_retry("diag", 5000);
    if (pt < 0 || dg < 0) {
        fprintf(stderr, "[gw] no bus\n");
        return 1;
    }
    fprintf(stderr, "[gw] up (powertrain <-> diag)\n");

    uds_state_t uds = {.session = SESS_DEFAULT};
    isotp_rx_t rx = {0};
    float tokens = DIAG_BUCKET_CAP;
    uint64_t last_token_ms = now_ms();
    rolling_ctr_t bms_ctr = {0};

    while (g_run) {
        // service both buses with a short poll each
        vcan_frame_t f;
        int r = vcan_recv(pt, &f, 2);
        if (r < 0) break;
        uint64_t now = now_ms();
        if (r == 1) {
            // learn vehicle state for DIDs/DTCs
            if (f.can_id == BMS_PACKSTATUS_ID && f.len >= BMS_PACKSTATUS_DLC &&
                frame_crc(f.data, BMS_PACKSTATUS_DLC, BMS_PACKSTATUS_DLC - 1) ==
                    f.data[BMS_PACKSTATUS_DLC - 1]) {
                bms_packstatus_unpack(&g_bms, f.data);
                rolling_ctr_check(&bms_ctr, g_bms.counter);
                g_bms_rx_ms = now;
                dtcs_update_from_bms(g_bms.faultflags);
            } else if (f.can_id == VCU_TORQUECMD_ID && f.len >= VCU_TORQUECMD_DLC) {
                vcu_torquecmd_unpack(&g_vcu, f.data);
            }
            // mirror allowlisted telemetry to the diag bus
            for (unsigned i = 0; i < sizeof k_mirror_ids / sizeof *k_mirror_ids; i++)
                if (f.can_id == k_mirror_ids[i]) {
                    vcan_send(dg, &f);
                    break;
                }
        }

        // refill diag tokens
        tokens += (float)(now - last_token_ms) * DIAG_TOKENS_PER_SEC / 1000.0f;
        if (tokens > DIAG_BUCKET_CAP) tokens = DIAG_BUCKET_CAP;
        last_token_ms = now;

        // S3 session timeout
        if (uds.session != SESS_DEFAULT &&
            now - uds.last_activity_ms > S3_TIMEOUT_MS) {
            uds.session = SESS_DEFAULT;
            uds.unlocked = 0;
        }

        r = vcan_recv(dg, &f, 2);
        if (r < 0) break;
        if (r != 1) continue;
        if (f.can_id != UDS_REQ_ID) continue; // diag bus is untrusted: drop
        if (tokens < 1.0f) continue;          // rate limited: drop
        tokens -= 1.0f;

        // ISO-TP receive state machine
        uint8_t pci = f.data[0] >> 4;
        if (pci == 0x0) { // SF
            uint8_t sn = f.data[0] & 0x0F;
            if (sn <= 7) uds_handle(dg, &uds, f.data + 1, sn);
        } else if (pci == 0x1) { // FF
            rx.total = (uint16_t)(((f.data[0] & 0x0F) << 8) | f.data[1]);
            if (rx.total > ISOTP_MAX) { rx.active = 0; continue; }
            memcpy(rx.buf, f.data + 2, 6);
            rx.got = 6;
            rx.next_sn = 1;
            rx.active = 1;
            vcan_frame_t fc = {0}; // FC.CTS, no block limit, no min sep
            fc.can_id = UDS_RESP_ID;
            fc.flags = 1;
            fc.data[0] = 0x30;
            fc.len = 8;
            vcan_send(dg, &fc);
        } else if (pci == 0x2 && rx.active) { // CF
            if ((f.data[0] & 0x0F) != (rx.next_sn & 0x0F)) {
                rx.active = 0; // sequence error: abort transfer
                continue;
            }
            uint16_t chunk = (uint16_t)(rx.total - rx.got > 7 ? 7 : rx.total - rx.got);
            memcpy(rx.buf + rx.got, f.data + 1, chunk);
            rx.got = (uint16_t)(rx.got + chunk);
            rx.next_sn++;
            if (rx.got >= rx.total) {
                rx.active = 0;
                uds_handle(dg, &uds, rx.buf, rx.total);
            }
        }
    }
    vcan_close(pt);
    vcan_close(dg);
    return 0;
}
