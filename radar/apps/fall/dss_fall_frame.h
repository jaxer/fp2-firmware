#ifndef FP2_DSS_FALL_FRAME_H
#define FP2_DSS_FALL_FRAME_H

#include "dss_adc.h"
#include "dss_fall_network.h"
#include "dss_points.h"

enum { FP2_DSS_FALL_RANGES = FP2_DSS_FALL_INPUT_HEIGHT };

typedef struct {
    Fp2DssRadarCube cube;
    Fp2DssAdc *adc;
    Fp2DssFallModel *model;
} Fp2DssFallFrame;

// Bind the dedicated mode 8 workspace and clear its classifier history.
// The frame task owns the workspace. Bind before starting RF and DMA.
bool fp2_dss_fall_frame_init(Fp2DssFallFrame *frame);

// Run once for each completed cube after the model transfer. A successful call
// advances the 50-frame history. Keep the computed score if publication retries.
bool fp2_dss_fall_frame_score(const Fp2DssFallFrame *frame, float *score);

// Set cloud.frame_number before the call. Fill the score and motion fields
// of the outgoing mode 8 frame. The detector supplies the cloud separately.
bool fp2_dss_fall_frame_measure(const Fp2DssFallFrame *frame, Fp2RadarFallFrameMessage *message);

// Generate steering after receiving antenna geometry and phase calibration.
void fp2_dss_fall_frame_set_antenna(const Fp2RadarAntennaConfig *antenna);

// Advance the mode 8 frame and write its selected parity bank and report.
// The caller synchronizes shared memory and owns the bank until acknowledgment.
bool fp2_dss_fall_frame_process(const Fp2DssFallFrame *frame, Fp2DssPointBanks *banks,
                                 uint32_t point_address, uint32_t frame_number,
                                 Fp2RadarFallFrameMessage *message);

#endif
