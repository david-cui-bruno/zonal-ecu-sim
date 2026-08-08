// Roundtrip test for the generated DBC pack/unpack header.
// Values chosen to exercise scaling, offsets, signed signals, and the
// 12-bit fields that straddle byte boundaries.
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "dbc_powertrain.h"

static int feq(float a, float b, float tol) { return fabsf(a - b) <= tol; }

int main(void) {
    // BMS_PackStatus: scaled floats + offset temp + 12-bit straddlers
    bms_packstatus_t bs = {
        .packvoltage = 397.42f,
        .packcurrent = -123.4f,
        .soc = 80.0f,
        .maxcelltemp = -12,      // exercises the -40 offset
        .mincellmv = 3211,
        .maxcellmv = 4190,
        .contactorstate = 2,
        .faultflags = 0xA5,
        .counter = 13,
        .crc = 0xEF,
    };
    uint8_t d[BMS_PACKSTATUS_DLC];
    bms_packstatus_pack(d, &bs);
    bms_packstatus_t out;
    bms_packstatus_unpack(&out, d);
    assert(feq(out.packvoltage, 397.42f, 0.01f));
    assert(feq(out.packcurrent, -123.4f, 0.1f));
    assert(feq(out.soc, 80.0f, 0.4f));
    assert(out.maxcelltemp == -12);
    assert(out.mincellmv == 3211);
    assert(out.maxcellmv == 4190);
    assert(out.contactorstate == 2);
    assert(out.faultflags == 0xA5);
    assert(out.counter == 13);
    assert(out.crc == 0xEF);

    // VCU_TorqueCmd: signed torque both directions
    vcu_torquecmd_t tc = {
        .torquereq = -250.7f,
        .torquelimit = 1500.0f,
        .drivemode = 4,
        .degradedreason = 2,
        .counter = 15,
        .crc = 0x11,
    };
    uint8_t d2[VCU_TORQUECMD_DLC];
    vcu_torquecmd_pack(d2, &tc);
    vcu_torquecmd_t out2;
    vcu_torquecmd_unpack(&out2, d2);
    assert(feq(out2.torquereq, -250.7f, 0.1f));
    assert(feq(out2.torquelimit, 1500.0f, 0.1f));
    assert(out2.drivemode == 4);
    assert(out2.degradedreason == 2);
    assert(out2.counter == 15);

    // SNS_Imu: negative accelerations
    sns_imu_t imu = {.accelx = -1.5f, .accely = 0.25f, .accelz = 0.981f,
                     .yawrate = -42.42f, .counter = 7, .crc = 0};
    uint8_t d3[SNS_IMU_DLC];
    sns_imu_pack(d3, &imu);
    sns_imu_t out3;
    sns_imu_unpack(&out3, d3);
    assert(feq(out3.accelx, -1.5f, 0.001f));
    assert(feq(out3.accely, 0.25f, 0.001f));
    assert(feq(out3.accelz, 0.981f, 0.001f));
    assert(feq(out3.yawrate, -42.42f, 0.01f));

    // Zero-value roundtrip must produce all-zero payload for zero-offset msgs
    vcu_torquecmd_t z = {0};
    uint8_t dz[VCU_TORQUECMD_DLC];
    vcu_torquecmd_pack(dz, &z);
    for (unsigned i = 0; i < VCU_TORQUECMD_DLC; i++) assert(dz[i] == 0);

    printf("test_dbc: OK\n");
    return 0;
}
