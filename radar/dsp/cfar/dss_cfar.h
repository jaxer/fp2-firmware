#ifndef FP2_DSS_CFAR_H
#define FP2_DSS_CFAR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint16_t range_count;
    uint16_t angle_count;
    uint8_t range_window;
    uint8_t range_guard;
    uint8_t angle_window;
    uint8_t angle_guard;
    uint8_t range_skip_low;
    uint8_t range_skip_high;
    uint8_t angle_skip_low;
    uint8_t angle_skip_high;
    bool angle_pass;
    bool peak_filter;
    bool difference_snr;
    float angle_threshold;
    float sidelobe_fraction;
} Fp2DssCfarConfig;

typedef struct {
    uint16_t range;
    uint16_t angle;
    float noise;
    float snr;
} Fp2DssCfarHit;

// Heatmap rows are contiguous, one per angle, with range_count powers per row.
// Both range arrays have range_count entries. Keep hits disjoint from all inputs.
// Results are ordered by angle, then range.
// Supports the normal detector when the two range edges and two angle edges are disjoint.
size_t fp2_dss_cfar(const Fp2DssCfarConfig *config, const float *heatmap,
                    const float *range_thresholds, const float *range_peaks,
                    Fp2DssCfarHit *hits, size_t capacity);

enum {
    FP2_DSS_SLEEP_CFAR_RANGES = 128,
    FP2_DSS_SLEEP_CFAR_ANGLES = 187,
    FP2_DSS_SLEEP_CFAR_MAX_HITS = 150,
};

// Mode 9 CA-SO detector. Heatmap and peak layouts match fp2_dss_cfar.
size_t fp2_dss_sleep_cfar(const float *heatmap, const float *range_peaks,
                         Fp2DssCfarHit *hits, size_t capacity);

// Same ordered hit prefix, with a row-boundary admission deadline. A zero
// budget selects the unbounded scan. Cycles use unsigned wrap.
size_t fp2_dss_sleep_cfar_bounded(const float *heatmap, const float *range_peaks,
    Fp2DssCfarHit *hits, size_t capacity, uint32_t started, uint32_t budget, bool *exhausted);

// Optional pure diagnostic output; the caller owns/zeros the counters and
// provides187 noise slots for selected_range. No hardware or wire dependency.
typedef struct {
    uint32_t cells,range_passes,angle_passes,peak_passes,angles_done;
    float candidate_power,candidate_noise;
    uint16_t candidate_range,candidate_angle;
    unsigned selected_range;
    float *noise;
} Fp2DssSleepCfarProbe;
size_t fp2_dss_sleep_cfar_observe(const float *heatmap,const float *range_peaks,
    Fp2DssCfarHit *hits,size_t capacity,uint32_t started,uint32_t budget,bool *exhausted,
    Fp2DssSleepCfarProbe *probe);

#endif
