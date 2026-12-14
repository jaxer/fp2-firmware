#include "dss_angle.h"
#include "dss_math.h"

#define HALF_PI 0x1.921fb6p+0f

static float invalid_direction(void) {
    union {
        uint32_t bits;
        float value;
    } word = {.bits = UINT32_C(0x7fffffff)};
    return word.value;
}

static float centroid_divide(float numerator, float denominator) {
    // Normalize the denominator before the reciprocal iteration.
    union {
        float value;
        uint32_t bits;
    } fraction = {.value = denominator};
    const int exponent = (int)((fraction.bits >> 23) & 255) - 127;
    fraction.bits = (fraction.bits & UINT32_C(0x807fffff)) | UINT32_C(0x3f800000);
    const float mantissa = fraction.value;
    float seed = reciprocal_estimate(mantissa);
    seed *= 2.0f - mantissa * seed;
    double reciprocal = (double)seed * (2.0 - (double)mantissa * seed);
    reciprocal *= 2.0 - (double)mantissa * reciprocal;
    union {
        uint64_t bits;
        double value;
    } scale = {.bits = (uint64_t)(1023 - exponent) << 52};
    return (float)(((double)numerator * scale.value) * reciprocal);
}

static float centroid(const float *power, uint16_t count, uint16_t peak) {
    const unsigned left = peak ? peak - 1 : 0;
    const unsigned right = peak + 1 < count ? peak + 1 : peak;
    const float weight = (power[peak] + power[left]) + power[right];
    if (weight == 0.0f) {
        return invalid_direction();
    }
    const float moment = (power[left] * (float)left + power[peak] * (float)peak) +
                         power[right] * (float)right;
    return centroid_divide(moment, weight);
}

static float arcsine_polynomial(float x) {
    const float square = x * x;
    const float fourth = square * square;
    const float sixth = fourth * square;
    const float eighth = fourth * fourth;
    const float tenth = fourth * sixth;
    const float twelfth = fourth * eighth;
    const float high = (tenth * 0x1.769578p-6f) +
                       twelfth * (0x1.527be8p-6f +
                                  (square * -0x1.67d028p-7f + fourth * 0x1.b232dep-5f));
    const float low = (square * 0x1.555456p-3f + fourth * 0x1.33578cp-4f) +
                      (sixth * 0x1.6c246cp-5f + eighth * 0x1.f5f0eep-6f);
    return x + x * (high + low);
}

static float complementary_root(float value) {
    if (value <= 0.0f) {
        return 0.0f;
    }
    const float half = 0.5f * value;
    float estimate = inverse_sqrt_estimate(value);
    estimate *= 1.5f - half * (estimate * estimate);
    estimate *= 1.5f - half * (estimate * estimate);
    return value * estimate;
}

static float arcsine(float value) {
    const float magnitude = fp2_dss_absolute(value);
    if (!(magnitude <= 1.0f)) {
        return invalid_direction();
    }
    float angle;
    if (magnitude > 0x1.6a09e6p-1f) {
        const float root = complementary_root(1.0f - magnitude * magnitude);
        angle = HALF_PI - arcsine_polynomial(root);
    } else {
        angle = arcsine_polynomial(magnitude);
    }
    return value < 0.0f ? -angle : angle;
}

static float elevation_cosine(float elevation) {
    const float shifted = HALF_PI + fp2_dss_absolute(elevation);
    const bool odd = shifted * 0x1.45f306p-2f > 0.5f;
    const float reduced = odd ? (shifted - 0x1.920000p+1f) - 0x1.fb5444p-11f : shifted;
    float sine = fp2_dss_absolute(reduced);
    if (sine >= 0x1p-12f) {
        sine = fp2_dss_reduced_sine(reduced);
    }
    return odd ? -sine : sine;
}

bool fp2_dss_project_fine_peak(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                               const float *power, uint16_t count, uint16_t peak,
                               Fp2DssDirection *direction) {
    if (peak >= count) {
        return false;
    }
    const float el_sine = grid->elevation_origin +
                          grid->elevation_step * centroid(power, count, peak);
    direction->elevation = arcsine(el_sine);

    const float az_sine = grid->azimuth_origin + grid->azimuth_step * (float)coarse_angle;
    const float cosine = elevation_cosine(direction->elevation);
    const float ratio = az_sine == 0.0f ? 0.0f : az_sine * refined_reciprocal(cosine);
    if (!(fp2_dss_absolute(ratio) < 1.0f)) {
        return false;
    }
    direction->azimuth = arcsine(ratio);
    direction->peak = power[peak];
    return true;
}
