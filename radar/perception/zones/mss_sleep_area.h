#ifndef FP2_RADAR_MSS_SLEEP_AREA_H
#define FP2_RADAR_MSS_SLEEP_AREA_H

#include "mss_sleep_tracking.h"
#include "radar_sleep_result_buffers.h"

enum {
    FP2_MSS_SLEEP_AREA_ANGLES = FP2_RADAR_SLEEP_HEATMAP_ANGLES,
    FP2_MSS_SLEEP_AREA_RANGE_STRIDE = FP2_RADAR_SLEEP_HEATMAP_RANGES,
    FP2_MSS_SLEEP_AREA_ENERGY_HISTORY = 20,
};

typedef struct {
    float sine[FP2_MSS_SLEEP_AREA_ANGLES];
    float cosine[FP2_MSS_SLEEP_AREA_ANGLES];
} Fp2MssSleepAreaAngles;

typedef struct {
    uint32_t count;
    float energy[FP2_MSS_SLEEP_AREA_ENERGY_HISTORY];
    float variation;
    float threshold;
    float stable_reference;
    float stable_sum;
    float stable_frames;
    float active_frames;
    float acquired;
    float below_threshold;
    uint16_t departure_limit;
    uint16_t reserved_118;
    float pending_energy;
    uint8_t presence;
    uint8_t reserved_125[3];
} Fp2MssSleepArea;

typedef struct {
    uint16_t consecutive_below;
    uint16_t longest_below;
    uint16_t frames;
    uint16_t frame_limit;
    float maximum;
    float minimum;
    float sum;
} Fp2MssSleepAreaCalibration;

typedef struct {
    float energy;
    float variation;
    float threshold;
    uint16_t threshold_to_save;
    bool save_threshold;
    bool presence;
} Fp2MssSleepAreaResult;

void fp2_mss_sleep_area_angles(Fp2MssSleepAreaAngles *angles);
void fp2_mss_sleep_area_init(Fp2MssSleepArea *state, Fp2MssSleepAreaCalibration *calibration,
                             uint16_t saved_threshold);

// Sum the bed region in the scene 9 DSS [angle][range] heatmap contributed to
// the first DPM result. Call before releasing the DSP result buffer.
float fp2_mss_sleep_area_energy(const Fp2MssSleepAreaAngles *angles, const Fp2MssSleepBed *bed,
                                const float heatmap[FP2_MSS_SLEEP_AREA_ANGLES][FP2_MSS_SLEEP_AREA_RANGE_STRIDE]);

// Use the last acquired flag and departure limit requested by ARM tracking.
// A save request carries the threshold for the existing settings writer.
Fp2MssSleepAreaResult fp2_mss_sleep_update_area(Fp2MssSleepArea *state, Fp2MssSleepAreaCalibration *calibration,
                                               float energy, bool acquired, uint16_t departure_limit,
                                               bool configuring_bed);

#endif
