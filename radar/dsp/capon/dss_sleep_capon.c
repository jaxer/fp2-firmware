#include "dss_sleep_capon.h"
#include "dss_math.h"

#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#elif defined(__TMS320C6X__)
#include <c6x_intrinsics.h>
#endif

const Fp2DssDirectionGrid fp2_dss_sleep_capon_grid = {
    .elevation_origin = -0x1.5e3a86p-2f,
    .elevation_step = 0x1.a4463ap-6f,
    .azimuth_origin = -0x1.e11f64p-1f,
    .azimuth_step = 0x1.49e9a4p-7f,
};

const uint8_t fp2_dss_sleep_azimuth_order[FP2_DSS_SLEEP_AZIMUTH_ANTENNAS] = {4, 6, 8, 10};

void fp2_dss_sleep_capon_steering(const Fp2RadarPhaseCalibration *calibration,
                                  Fp2DssComplexImRe *azimuth, Fp2DssComplexImRe *elevation) {
    static const int8_t x[] = {-2, -2, -3, -3, 0, 0, -1, -1, -2, -2, -3, -3};
    static const int8_t z[] = {-2, -3, -2, -3, 0, -1, 0, -1, 0, -1, 0, -1};
    Fp2DssComplexImRe phase[FP2_RADAR_ANTENNAS];
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        const float sign = antenna % 2 == 0 ? -1.0f : 1.0f;
        phase[antenna].imaginary = sign * calibration->pairs[antenna].imaginary;
        phase[antenna].real = sign * calibration->pairs[antenna].real;
    }
    fp2_dss_generate_steering(fp2_dss_sleep_capon_grid.azimuth_origin, fp2_dss_sleep_capon_grid.azimuth_step,
                             FP2_DSS_SLEEP_AZIMUTH_BINS, x, FP2_RADAR_ANTENNAS, phase, azimuth);
    fp2_dss_generate_steering(fp2_dss_sleep_capon_grid.elevation_origin, fp2_dss_sleep_capon_grid.elevation_step,
                             FP2_DSS_SLEEP_ELEVATION_BINS, z, FP2_RADAR_ANTENNAS, NULL, elevation);
}

#if !defined(__TI_COMPILER_VERSION__)
#ifdef __TMS320C6X__
typedef union {
    Fp2DssIq16 sample;
    int32_t word;
} PackedIq16;
#else
static int16_t clamp_sample(int value) {
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)value;
}
#endif

static Fp2DssIq16 add_samples(Fp2DssIq16 left, Fp2DssIq16 right) {
#ifdef __TMS320C6X__
    const PackedIq16 a = {.sample = left}, b = {.sample = right};
    return ((PackedIq16){.word = _sadd2(a.word, b.word)}).sample;
#else
    return (Fp2DssIq16){
        clamp_sample((int)left.imaginary + right.imaginary),
        clamp_sample((int)left.real + right.real),
    };
#endif
}

static Fp2DssIq16 subtract_samples(Fp2DssIq16 left, Fp2DssIq16 right) {
#ifdef __TMS320C6X__
    const PackedIq16 a = {.sample = left}, b = {.sample = right};
    return ((PackedIq16){.word = _ssub2(a.word, b.word)}).sample;
#else
    return (Fp2DssIq16){
        clamp_sample((int)left.imaginary - right.imaginary),
        clamp_sample((int)left.real - right.real),
    };
#endif
}

#endif

bool fp2_dss_sleep_decode_capon_bpm(Fp2DssIq16 range[FP2_DSS_SLEEP_CAPON_SAMPLES],
                                    uint8_t positive_phase, uint8_t negative_phase) {
    enum { PHYSICAL_CHIRPS = 3, RECEIVERS = 4 };
    if (positive_phase >= PHYSICAL_CHIRPS || negative_phase >= PHYSICAL_CHIRPS ||
        positive_phase == negative_phase) {
        return false;
    }

    const unsigned tdm_phase = PHYSICAL_CHIRPS - positive_phase - negative_phase;
#if defined(__TI_COMPILER_VERSION__)
    for (unsigned loop = 0; loop < FP2_DSS_SLEEP_CAPON_LOOPS; ++loop) {
        Fp2DssIq16 *const positive = range + RECEIVERS * positive_phase;
        Fp2DssIq16 *const negative = range + RECEIVERS * negative_phase;
        Fp2DssIq16 *const tdm = range + RECEIVERS * tdm_phase;
        for (unsigned rx = 0; rx < RECEIVERS; ++rx) {
            const unsigned plus = _mem4_const(positive + rx);
            const unsigned minus = _mem4_const(negative + rx);
            const unsigned unmodulated = _mem4_const(tdm + rx);
            _mem4(positive + rx) = _sadd2(plus, minus);
            _mem4(negative + rx) = _ssub2(plus, minus);
            _mem4(tdm + rx) = _sadd2(unmodulated, unmodulated);
        }
        range += FP2_RADAR_ANTENNAS;
    }
#else
    for (unsigned loop = 0; loop < FP2_DSS_SLEEP_CAPON_LOOPS; ++loop) {
        Fp2DssIq16 *const positive = range + RECEIVERS * positive_phase;
        Fp2DssIq16 *const negative = range + RECEIVERS * negative_phase;
        Fp2DssIq16 *const tdm = range + RECEIVERS * tdm_phase;
        for (unsigned rx = 0; rx < RECEIVERS; ++rx) {
            const Fp2DssIq16 plus = positive[rx];
            const Fp2DssIq16 minus = negative[rx];
            const Fp2DssIq16 unmodulated = tdm[rx];
            positive[rx] = add_samples(plus, minus);
            negative[rx] = subtract_samples(plus, minus);
            tdm[rx] = add_samples(unmodulated, unmodulated);
        }
        range += FP2_RADAR_ANTENNAS;
    }
#endif
    return true;
}

void fp2_dss_sleep_condition_capon_range(const Fp2DssIq16 input[restrict FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssIq16 output[restrict FP2_DSS_SLEEP_CAPON_SAMPLES],
                                         Fp2DssComplexImRe mean[restrict FP2_RADAR_ANTENNAS]) {
    const unsigned half = FP2_DSS_SLEEP_CAPON_LOOPS / 2;
    const float reciprocal = refined_reciprocal(FP2_DSS_SLEEP_CAPON_LOOPS);
#if defined(__TI_COMPILER_VERSION__)
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        int32_t sum_q = 0, sum_i = 0;
        for (unsigned loop = 0; loop < half; ++loop) {
            const unsigned a = _mem4_const(input + loop * FP2_RADAR_ANTENNAS + antenna);
            const unsigned b = _mem4_const(input + (loop + half) * FP2_RADAR_ANTENNAS + antenna);
            const int pair = _sadd2(a, b);
            sum_q += (int16_t)pair;
            sum_i += pair >> 16;
        }
        const float q = (float)sum_q * reciprocal, i = (float)sum_i * reciprocal;
        mean[antenna] = (Fp2DssComplexImRe){q, i};
        const unsigned offset = _pack2(_spint(i), _spint(q));
        for (unsigned loop = 0; loop < FP2_DSS_SLEEP_CAPON_LOOPS; ++loop) {
            const unsigned sample = _mem4_const(input + loop * FP2_RADAR_ANTENNAS + antenna);
            _mem4(output + antenna * FP2_DSS_SLEEP_CAPON_LOOPS + loop) = _ssub2(sample, offset);
        }
    }
#else
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        int32_t sum_q = 0;
        int32_t sum_i = 0;
        for (unsigned loop = 0; loop < half; ++loop) {
            const Fp2DssIq16 first = input[loop * FP2_RADAR_ANTENNAS + antenna];
            const Fp2DssIq16 second = input[(loop + half) * FP2_RADAR_ANTENNAS + antenna];
            const Fp2DssIq16 pair = add_samples(first, second);
            sum_q += pair.imaginary;
            sum_i += pair.real;
        }
        mean[antenna] = (Fp2DssComplexImRe){(float)sum_q * reciprocal, (float)sum_i * reciprocal};
        // Each mean uses 24 saturated sums divided by 48, so its rounded
        // signed components fit in the two packed halfwords.
        const Fp2DssIq16 offset = {
            (int16_t)fp2_dss_nearest_integer(mean[antenna].imaginary),
            (int16_t)fp2_dss_nearest_integer(mean[antenna].real),
        };
        for (unsigned loop = 0; loop < FP2_DSS_SLEEP_CAPON_LOOPS; ++loop) {
            const Fp2DssIq16 sample = input[loop * FP2_RADAR_ANTENNAS + antenna];
            output[antenna * FP2_DSS_SLEEP_CAPON_LOOPS + loop] = subtract_samples(sample, offset);
        }
    }
#endif
}

bool fp2_dss_sleep_capon_range(Fp2DssSleepCaponRange *restrict workspace, Fp2DssIq16 *restrict raw,
                               uint8_t positive_phase, uint8_t negative_phase,
                               const Fp2DssComplexImRe *azimuth, size_t range_stride,
                               float *heatmap_range, float *peak) {
    if (!fp2_dss_sleep_decode_capon_bpm(raw, positive_phase, negative_phase)) {
        return false;
    }

    fp2_dss_sleep_condition_capon_range(raw, workspace->samples, workspace->mean);
    for (unsigned sample = 0; sample < FP2_DSS_SLEEP_CAPON_SAMPLES; ++sample) {
        raw[sample] = workspace->samples[sample];
    }
    const uint8_t antennas = FP2_DSS_SLEEP_AZIMUTH_ANTENNAS;
    fp2_dss_estimate_covariance(workspace->samples, fp2_dss_sleep_azimuth_order, NULL,
                               antennas, FP2_DSS_SLEEP_CAPON_LOOPS, workspace->matrix);
    fp2_dss_pack_covariance(workspace->matrix, antennas, 0.001f, workspace->inverse, workspace->packed);
    *peak = fp2_dss_four_antenna_spectrum(workspace->packed, azimuth, fp2_dss_sleep_azimuth_order,
                                         FP2_DSS_SLEEP_AZIMUTH_BINS, true, range_stride, heatmap_range);
    return true;
}
