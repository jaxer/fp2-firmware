#ifndef FP2_MSS_SLEEP_DPM_CONFIG_H
#define FP2_MSS_SLEEP_DPM_CONFIG_H

#include "radar_antenna.h"
#include "sleep_dpm.h"

typedef struct {
    uint8_t range[FP2_SLEEP_DPM_MSS_RANGE_BYTES];
    uint8_t dsp_subframe[FP2_SLEEP_DPM_DSS_SUBFRAME_BYTES];
    uint8_t tracker[FP2_SLEEP_DPM_MSS_TRACKER_BYTES];
} Fp2MssSleepDpmConfig;

typedef struct {
    uint32_t cube_address;
    uint32_t cube_bytes;
    uint32_t l3_bytes;
    uint32_t l3_used;
    uint32_t l2_bytes;
    uint32_t l2_used;
    uint32_t heap_bytes;
    uint32_t heap_used;
    uint32_t heap_high_water;
} Fp2MssSleepDpmRangeMemory;

// Range acquisition uses the shared L3 layout.
// Populate the L2 and heap usage fields when reporting allocator statistics.
extern const Fp2MssSleepDpmRangeMemory fp2_mss_sleep_dpm_range_memory;
extern const Fp2RadarPhaseCalibration fp2_mss_sleep_dpm_default_phase;

// Construct the fixed sleep profile from its RF acquisition, DSP and tracker
// settings. A null phase uses the default sleep-mode calibration.
void fp2_mss_sleep_dpm_configure(Fp2MssSleepDpmConfig *config, const Fp2RadarPhaseCalibration *phase);
void fp2_mss_sleep_dpm_set_range_memory(Fp2MssSleepDpmConfig *config,
                                        const Fp2MssSleepDpmRangeMemory *memory);

#endif
