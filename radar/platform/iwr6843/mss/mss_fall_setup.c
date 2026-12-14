#include "mss_fall_setup.h"

#include <string.h>

static const Fp2RadarPhaseCalibration fall_calibration = {
    .range_bias = 0.0f,
    .pairs = {
        {0x1p+0f, 0x0p+0f},
        {-0x1.ec52e8p-1f, -0x1.76d656p-2f},
        {0x1.f28d44p-1f, 0x1.bf212ep-3f},
        {-0x1.ef2ef0p-1f, -0x1.37a9a0p-2f},
        {0x1.c4382ap-1f, -0x1.56cacep-3f},
        {-0x1.d954ecp-1f, -0x1.69c4dap-3f},
        {0x1.d6108cp-1f, 0x1.773190p-7f},
        {-0x1.d62baep-1f, -0x1.2f1456p-4f},
        {0x1.dce5d6p-1f, -0x1.fd102cp-4f},
        {-0x1.ddbb38p-1f, -0x1.ea4d2cp-3f},
        {0x1.ddce9ep-1f, 0x1.72a9d6p-4f},
        {-0x1.e2619ep-1f, -0x1.3184c2p-3f},
    },
};

static void pad_message(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]) {
    memset(message + FP2_RADAR_MAILBOX_BYTES, 0,
           FP2_RADAR_FALL_MAILBOX_BYTES - FP2_RADAR_MAILBOX_BYTES);
}

void fp2_mss_fall_encode_calibration(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]) {
    fp2_radar_encode_calibration(message, &fall_calibration);
    pad_message(message);
}

void fp2_mss_fall_encode_sensitivity(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES], uint8_t level) {
    fp2_radar_encode_sensitivity(message, level);
    pad_message(message);
}

void fp2_mss_fall_encode_geometry(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]) {
    fp2_radar_encode_geometry(message, &fp2_radar_normal_geometry);
    pad_message(message);
}
