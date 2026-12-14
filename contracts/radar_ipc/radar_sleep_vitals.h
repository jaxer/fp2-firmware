#ifndef FP2_RADAR_SLEEP_VITALS_H
#define FP2_RADAR_SLEEP_VITALS_H

#include <stdint.h>
#include <stdbool.h>

enum {
    FP2_RADAR_SLEEP_VITALS_SIZE = 652,
    FP2_RADAR_SLEEP_TRACE_SAMPLES = 15,
};

// The third DPM result buffer in the little-endian radar layout.
typedef struct {
    uint16_t target_id;
    uint16_t range_bin;
    float breath_deviation;
    float heart_deviation;
    float heart_rate;
    float breath_rate;
    float waveforms[2][FP2_RADAR_SLEEP_TRACE_SAMPLES];
    uint8_t auxiliary[512];
} Fp2RadarSleepDspVitals;

// Optional profiling observer; implemented by the sleep application, never MMIO
// in a DSP kernel. This is a link-time port, not part of the shared-memory ABI.
enum { FP2_SLEEP_TRACE_WAVEFORMS, FP2_SLEEP_TRACE_FFT, FP2_SLEEP_TRACE_POWER, FP2_SLEEP_TRACE_RATES };
#ifdef FP2_RADAR_BENCH
void fp2_dss_sleep_trace(unsigned stage, bool begin);
#define FP2_SLEEP_TRACE(stage, begin) fp2_dss_sleep_trace(stage, begin)
#else
#define FP2_SLEEP_TRACE(stage, begin) ((void)0)
#endif

#endif
