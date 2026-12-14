#include "mss_sleep_rf.h"

#define LE16(value) (uint8_t)(value), (uint8_t)((value) >> 8)
#define LE32(value) LE16(value), LE16((value) >> 16)
#define CHIRP(index, tx) \
    {LE16(index), LE16(index), LE16(0), LE16(0), LE32(0), LE32(0), LE16(0), LE16(tx)}
#define BPM(first, last, phase) {LE16(first), LE16(last), LE16(phase), LE16(0)}

const Fp2MssSleepWaveform fp2_mss_sleep_waveform = {
    .profile = {
        LE16(0), LE16(0),
        LE32(0x5a000000), LE32(3000), LE32(100), LE32(1000),  // 60.75 GHz, time fields in 10 ns units.
        LE32(0), LE32(0), LE16(5523), LE16(100),             // TX backoff and phase, slope and TX start.
        LE16(FP2_MSS_SLEEP_ADC_SAMPLES), LE16(10785),         // Samples and rate in ksps.
        2, 1, LE16(0), LE16(36), LE16(0),                   // HPFs, calibration, RX gain and reserve.
    },
    .chirps = {CHIRP(0, 5), CHIRP(1, 2), CHIRP(2, 5)},
    .frame = {
        LE16(0), LE16(0), LE16(FP2_MSS_SLEEP_CHIRPS - 1), LE16(FP2_MSS_SLEEP_LOOPS),
        LE16(0), LE16(0), LE32(FP2_MSS_SLEEP_FRAME_MS * 200000),  // Continuous frames, 5 ns units.
        LE16(1), LE16(0), LE32(0),
    },
    .bpm_chirps = {BPM(0, 1, 0), BPM(2, 2, 48)},
};
