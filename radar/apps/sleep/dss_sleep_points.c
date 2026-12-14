#include "dss_sleep_points.h"
#include "dss_math.h"

#include <float.h>

static int16_t quantize_snr(float snr) {
    const float scaled = snr * 8.0f;
    int32_t truncated;
#if defined(__TI_COMPILER_VERSION__)
    // cl6x lowers the scalar conversion to SPTRUNC (verified in the listing).
    truncated = (int32_t)scaled;
#elif defined(__TMS320C6X__)
    __asm__("sptrunc .L1 %1,%0\n\tnop 3" : "=a"(truncated) : "a"(scaled));
#else
    const union {
        float value;
        uint32_t bits;
    } word = {.value = scaled};
    if (fp2_dss_absolute(scaled) < 0x1p31f) {
        truncated = (int32_t)scaled;
    } else {
        truncated = (word.bits >> 31) ? INT32_MIN : INT32_MAX;
    }
#endif
    const uint16_t low = (uint16_t)truncated;
    return low <= INT16_MAX ? (int16_t)low : (int16_t)((int32_t)low - 65536);
}

void fp2_dss_sleep_start_points(Fp2RadarSleepPoints *record) {
    record->count = 0;
    record->dynamic_count = 0;
    record->static_count = 0;
    record->benchmark_address = 0;
}

size_t fp2_dss_sleep_append_points(Fp2RadarSleepPoints *record, const Fp2DssSleepPointGrid *grid,
                                   const Fp2DssCfarHit *hit,
                                   const Fp2DssSleepPointDirection *directions,
                                   size_t direction_count, size_t bins_per_direction) {
    const float range = (float)hit->range * grid->range_step;
    if (range > FP2_DSS_SLEEP_POINT_MAX_METRES || record->count >= FP2_RADAR_SLEEP_POINT_CAPACITY) {
        return 0;
    }
    const size_t initial_count = record->count;
    size_t count = initial_count;
    for (size_t i = 0; i < direction_count && count < FP2_RADAR_SLEEP_POINT_CAPACITY; ++i) {
        const Fp2DssSleepPointDirection *direction = &directions[i];
        float snr = hit->snr;
        if (direction_count != 1) {
            const float peak = direction->peak_power;
            snr = peak == 0.0f || (fp2_dss_absolute(hit->noise) > FLT_MAX &&
                   fp2_dss_absolute(peak) <= FLT_MAX)
                ? 0.0f : peak * refined_reciprocal(hit->noise);
        }
        const int16_t quality = quantize_snr(snr);
        for (size_t j = 0; j < bins_per_direction && count < FP2_RADAR_SLEEP_POINT_CAPACITY; ++j) {
            int bin = direction->doppler_bins[j];
            if (bin > grid->doppler_fft_size / 2) {
                bin -= grid->doppler_fft_size;
            }
            if (grid->stationary_only) {
                const int threshold = grid->stationary_bins;
                if (bin < -threshold || bin > threshold) {
                    continue;
                }
                bin = 0;
            }
            record->points[count] = (Fp2RadarSleepPolarPoint){
                .range = range,
                .azimuth = direction->azimuth,
                .elevation = direction->elevation,
                .radial_velocity = (float)bin * grid->velocity_step,
            };
            record->quality[count].snr = quality;
            ++count;
        }
    }
    record->count = count;
    record->dynamic_count += count - initial_count;
    return count - initial_count;
}
