#ifndef FP2_DSS_SLEEP_FILTER_H
#define FP2_DSS_SLEEP_FILTER_H

enum {
    FP2_DSS_SLEEP_BREATHING_SECTIONS = 2,
    FP2_DSS_SLEEP_HEARTBEAT_SECTIONS = 6,
};

typedef struct {
    float recent;
    float older;
} Fp2DssSleepFilterDelay;

typedef struct {
    Fp2DssSleepFilterDelay breathing[FP2_DSS_SLEEP_BREATHING_SECTIONS];
    Fp2DssSleepFilterDelay heartbeat[FP2_DSS_SLEEP_HEARTBEAT_SECTIONS];
} Fp2DssSleepFilters;

void fp2_dss_sleep_filter_reset(Fp2DssSleepFilters *filters);

// At each new range bin, reset the initial sections only. The
// remaining sections continue from the preceding bin's final delays.
void fp2_dss_sleep_filter_begin_bin(Fp2DssSleepFilters *filters);

// Filter one adjacent phase difference through the two mode 9 bands.
void fp2_dss_sleep_filter(Fp2DssSleepFilters *filters, float phase_difference,
                          float *breathing, float *heartbeat);

#endif
