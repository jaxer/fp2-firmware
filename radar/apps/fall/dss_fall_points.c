#include "dss_fall_points.h"

#include "dss_fall_cfar.h"
#include "dss_fall_fft.h"
#include "dss_bench.h"

enum {
    RANGES = FP2_DSS_FALL_INPUT_HEIGHT,
    BINS = FP2_DSS_FALL_INPUT_WIDTH,
    ANGLES = FP2_DSS_FALL_ANGLE_BINS,
    ANTENNAS = FP2_RADAR_ANTENNAS,
    RANGE_GUARD = 3,
};

static void gather_doppler(const Fp2DssIq16 *conditioned, size_t range, size_t antenna,
                            Fp2DssFallDopplerScratch *scratch) {
    const Fp2DssIq16 *chirps = conditioned + (range * ANTENNAS + antenna) * BINS;
    for (size_t chirp = 0; chirp < BINS; ++chirp) {
        scratch->conditioned[2 * chirp] = chirps[chirp].imaginary;
        scratch->conditioned[2 * chirp + 1] = chirps[chirp].real;
    }
}

bool fp2_dss_fall_detect(const Fp2DssIq16 *conditioned,
                          const Fp2DssFallDopplerCoefficients *coefficients,
                          Fp2DssFallDetectionGrid *grid, Fp2DssFallDopplerScratch *scratch,
                          Fp2DssFallPresence *presence) {
    FP2_BENCH_BEGIN(detector);
    if (presence != NULL) {
        fp2_dss_fall_presence_begin(presence);
    }
    for (size_t range = 0; range + 1 < RANGES; ++range) {
        // The integer detector keeps only the last antenna's FFT magnitude.
        // The float presence spectrum sums the same FFTs across all antennas.
        float power[BINS];
        for (size_t bin = 0; bin < BINS; ++bin) {
            power[bin] = 0.0f;
        }
        const size_t first_antenna = presence == NULL ? ANTENNAS - 1 : 0;
        for (size_t antenna = first_antenna; antenna < ANTENNAS; ++antenna) {
            gather_doppler(conditioned, range, antenna, scratch);
            const bool transformed = presence == NULL
                ? fp2_dss_fall_doppler_transform(coefficients, scratch)
                : fp2_dss_fall_doppler_add_conditioned_power(coefficients, scratch, power);
            if (!transformed) {
                return false;
            }
        }
        // After priming range zero the next DMA source is the current range
        // again, so the CFAR and presence rows begin 0, 0, 1, 2…
        if (range == 0) {
            fp2_dss_fall_cfar_magnitudes(scratch->spectrum, grid->magnitude);
            if (presence != NULL) {
                fp2_dss_fall_presence_bin(presence, 0, power, BINS);
            }
        }
        fp2_dss_fall_cfar_magnitudes(scratch->spectrum, grid->magnitude + (range + 1) * BINS);
        if (presence != NULL) {
            fp2_dss_fall_presence_bin(presence, range + 1, power, BINS);
        }
    }
#ifdef FP2_RADAR_BENCH
    FP2_BENCH_END(detector, presence == NULL ? FP2_FALL_BENCH_DYNAMIC_DETECT : FP2_FALL_BENCH_STATIC_DETECT);
    FP2_BENCH_BEGIN(cfar);
    const bool result = fp2_dss_fall_cfar(grid->magnitude, grid->integral, grid->mask, RANGES);
    FP2_BENCH_END(cfar, FP2_FALL_BENCH_CFAR);
    return result;
#else
    return fp2_dss_fall_cfar(grid->magnitude, grid->integral, grid->mask, RANGES);
#endif
}

static uint16_t angle_peak(const Fp2DssFallSteering weights[ANTENNAS][ANGLES],
                            const Fp2DssFallQ31 samples[ANTENNAS],
                            Fp2DssFallPointScratch *scratch, float *power) {
    fp2_dss_fall_angle_spectrum(scratch->angles, weights, samples);
    return fp2_dss_fall_angle_peak(scratch->angles, scratch->angle_power, power);
}

static bool refine_point(size_t range, size_t bin, const Fp2DssFallSteeringTables *steering,
                          Fp2DssFallPointScratch *scratch, Fp2RadarPoint *point) {
    const size_t fft_bin = bin ^ (BINS / 2);
    Fp2DssFallQ31 samples[ANTENNAS];
    for (size_t antenna = 0; antenna < ANTENNAS; ++antenna) {
        samples[antenna] = fp2_dss_fall_q31_rotate(scratch->spectrum[antenna][fft_bin],
                                                 steering->calibration[antenna]);
    }
    float power;
    const uint16_t elevation_bin = angle_peak(steering->elevation, samples, scratch, &power);
    for (size_t antenna = 0; antenna < ANTENNAS; ++antenna) {
        samples[antenna] = fp2_dss_fall_angle_rotate(samples[antenna], steering->elevation[antenna][elevation_bin]);
    }
    const uint16_t azimuth_bin = angle_peak(steering->azimuth, samples, scratch, &power);
    const volatile double ratio = (double)steering->direction[azimuth_bin].imaginary /
                                  (double)steering->direction[elevation_bin].real;
    point->range = (float)range * 0x1.991e98p-5f;
    point->radial_velocity = (float)((int)bin - BINS / 2) * 0x1.437f4ep-3f;
    if (!fp2_dss_fall_angle_project((float)ratio, elevation_bin, &point->azimuth, &point->elevation)) {
        return false;
    }
    point->snr = fp2_dss_fall_angle_score(power);
    return true;
}

#ifdef FP2_RADAR_BENCH
static bool timed_refine_point(size_t range, size_t bin, const Fp2DssFallSteeringTables *steering,
                               Fp2DssFallPointScratch *scratch, Fp2RadarPoint *point) {
    FP2_BENCH_BEGIN(refine);
    FP2_BENCH_COUNT(FP2_MODE_ATTEMPTS);
    const bool result = refine_point(range, bin, steering, scratch, point);
    if (!result) FP2_BENCH_COUNT(FP2_MODE_REJECTED);
    FP2_BENCH_END(refine, FP2_FALL_BENCH_ANGLE);
    return result;
}
#define refine_point timed_refine_point
#endif

size_t fp2_dss_fall_points_bounded(const Fp2DssIq16 *conditioned,
                            const Fp2DssFallDopplerCoefficients *coefficients,
                            const Fp2DssFallDetectionGrid *grid, const Fp2DssFallSteeringTables *steering,
                            Fp2DssFallPointScratch *scratch, Fp2RadarPoint *points, size_t capacity,
                            size_t *remaining) {
    size_t count = 0;
    for (size_t range = RANGE_GUARD; range < RANGES - RANGE_GUARD && count < capacity &&
         (remaining == NULL || *remaining != 0); ++range) {
        bool have_spectra = false;
        for (size_t bin = 0; bin < BINS && count < capacity && (remaining == NULL || *remaining != 0); ++bin) {
            if (!grid->mask[range * BINS + bin]) {
                continue;
            }
            if (!have_spectra) {
                FP2_BENCH_BEGIN(spectra);
                FP2_BENCH_COUNT(FP2_MODE_RANGES);
                for (size_t antenna = 0; antenna < ANTENNAS; ++antenna) {
                    // This pass addresses the actual row, including when its
                    // corresponding mask row came from the preceding range.
                    gather_doppler(conditioned, range, antenna, &scratch->doppler);
                    if (!fp2_dss_fall_doppler_transform(coefficients, &scratch->doppler)) {
                        return count;
                    }
                    for (size_t fft_bin = 0; fft_bin < BINS; ++fft_bin) {
                        scratch->spectrum[antenna][fft_bin] = scratch->doppler.spectrum[fft_bin];
                    }
                }
                FP2_BENCH_END(spectra, FP2_FALL_BENCH_SELECTED_FFT);
                have_spectra = true;
            }
            if (remaining != NULL) --*remaining;
            if (refine_point(range, bin, steering, scratch, points + count)) {
                ++count;
            }
        }
    }
    return count;
}

size_t fp2_dss_fall_points(const Fp2DssIq16 *conditioned,
                            const Fp2DssFallDopplerCoefficients *coefficients,
                            const Fp2DssFallDetectionGrid *grid, const Fp2DssFallSteeringTables *steering,
                            Fp2DssFallPointScratch *scratch, Fp2RadarPoint *points, size_t capacity) {
    return fp2_dss_fall_points_bounded(conditioned, coefficients, grid, steering,
                                       scratch, points, capacity, NULL);
}
