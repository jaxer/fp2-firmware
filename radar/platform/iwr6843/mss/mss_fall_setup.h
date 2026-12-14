#ifndef FP2_RADAR_MSS_FALL_SETUP_H
#define FP2_RADAR_MSS_FALL_SETUP_H

#include "radar_antenna.h"

void fp2_mss_fall_encode_calibration(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]);
void fp2_mss_fall_encode_sensitivity(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES], uint8_t level);
void fp2_mss_fall_encode_geometry(uint8_t message[FP2_RADAR_FALL_MAILBOX_BYTES]);

#endif
