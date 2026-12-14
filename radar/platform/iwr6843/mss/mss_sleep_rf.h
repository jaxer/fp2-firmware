#ifndef FP2_MSS_SLEEP_RF_H
#define FP2_MSS_SLEEP_RF_H

#include <stdint.h>

enum {
    FP2_MSS_SLEEP_ADC_SAMPLES = 96,
    FP2_MSS_SLEEP_CHIRPS = 3,
    FP2_MSS_SLEEP_LOOPS = 48,
    FP2_MSS_SLEEP_FRAME_MS = 70,
};

// Native radar-link payloads for the fixed, single-subframe mode 9 waveform.
// The two BPM records apply respectively to chirps 0–1 and chirp 2.
typedef struct {
    uint8_t profile[44];
    uint8_t chirps[FP2_MSS_SLEEP_CHIRPS][20];
    uint8_t frame[24];
    uint8_t bpm_chirps[2][8];
} Fp2MssSleepWaveform;

extern const Fp2MssSleepWaveform fp2_mss_sleep_waveform;

#endif
