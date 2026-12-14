#include "dss_steering.h"
#include "dss_math.h"

const Fp2DssDirectionGrid fp2_dss_normal_grid = {
    .elevation_origin = -0x1.491b74p-1f,
    .elevation_step = 0x1.8aedbep-7f,
    .azimuth_origin = -0x1.f0ca9ap-1f,
    .azimuth_step = 0x1.39c354p-7f,
};

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(steering_sine)
#endif
static inline float steering_sine(float angle) {
    const int half_turns = fp2_dss_nearest_integer(angle * 0x1.45f306p-2f);
    const float turns = (float)half_turns;
    const float reduced = (angle - turns * 0x1.920000p+1f) - turns * 0x1.fb5444p-11f;
    const float sine = fp2_dss_reduced_sine(reduced);
    return half_turns % 2 != 0 ? -sine : sine;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_generate_steering, "--opt_for_speed=2")
#endif
void fp2_dss_generate_steering(float origin, float step, uint16_t bins,
                               const int8_t *restrict positions, uint8_t antenna_count,
                               const Fp2DssComplexImRe *restrict phase,
                               Fp2DssComplexImRe *restrict table) {
    if (!bins) {
        return;
    }
    // Build uncalibrated columns first. Repeated positions have exactly the
    // same angle and ordered direction recurrence, so their stored words copy.
    for (unsigned antenna = 0; antenna < antenna_count; ++antenna) {
        unsigned first = 0;
        for (; first < antenna; ++first) {
            if (positions[first] == positions[antenna]) {
                break;
            }
        }
        if (first < antenna) {
            const Fp2DssComplexImRe *restrict source = table + first;
            Fp2DssComplexImRe *restrict output = table + antenna;
            for (unsigned bin = 0; bin < bins; ++bin) {
                output[(size_t)bin * antenna_count] = source[(size_t)bin * antenna_count];
            }
        } else {
            float direction = origin;
            const float position = (float)positions[antenna] * -0x1.921fb6p+1f;
            for (unsigned bin = 0; bin < bins; ++bin) {
                const float angle = position * direction;
                const float imaginary = steering_sine(angle);
                const float real = steering_sine(fp2_dss_absolute(angle) + 0x1.921fb6p+0f);
                table[(size_t)bin * antenna_count + antenna] = (Fp2DssComplexImRe){imaginary, real};
                direction += step;
            }
        }
    }
    if (phase) {
        for (unsigned antenna = 0; antenna < antenna_count; ++antenna) {
            const Fp2DssComplexImRe coefficient = phase[antenna];
            for (unsigned bin = 0; bin < bins; ++bin) {
                Fp2DssComplexImRe *entry = table + (size_t)bin * antenna_count + antenna;
                const float real = entry->real, imag = entry->imaginary;
                *entry = (Fp2DssComplexImRe){
                    .imaginary = real * coefficient.imaginary + imag * coefficient.real,
                    .real = real * coefficient.real - imag * coefficient.imaginary,
                };
            }
        }
    }
}

void fp2_dss_normal_azimuth(const Fp2RadarAntennaConfig *config, Fp2DssComplexImRe *table) {
    fp2_dss_generate_steering(fp2_dss_normal_grid.azimuth_origin,
                              fp2_dss_normal_grid.azimuth_step, FP2_DSS_AZIMUTH_BINS,
                              config->geometry.azimuth, FP2_DSS_HEATMAP_ANTENNAS,
                              config->calibration.pairs, table);
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_rotate_steering, "--opt_for_speed=4")
#endif
void fp2_dss_rotate_steering(Fp2DssComplexImRe *restrict azimuth,
                             const Fp2DssComplexImRe *restrict elevation, uint16_t rows) {
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
    for (uint16_t row = 0; row < rows; ++row) {
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
        for (size_t antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna, ++azimuth) {
            const Fp2DssComplexImRe az = *azimuth;
            const Fp2DssComplexImRe el = elevation[antenna];
            azimuth->imaginary = az.real * el.imaginary + az.imaginary * el.real;
            azimuth->real = az.real * el.real - az.imaginary * el.imaginary;
        }
    }
}

void fp2_dss_normal_steering(const Fp2RadarAntennaConfig *config,
                            Fp2DssComplexImRe *azimuth, Fp2DssComplexImRe *elevation) {
    fp2_dss_normal_azimuth(config, azimuth);
    fp2_dss_generate_steering(fp2_dss_normal_grid.elevation_origin,
                              fp2_dss_normal_grid.elevation_step, FP2_DSS_ELEVATION_BINS,
                              config->geometry.elevation, FP2_DSS_HEATMAP_ANTENNAS,
                              NULL, elevation);
}
