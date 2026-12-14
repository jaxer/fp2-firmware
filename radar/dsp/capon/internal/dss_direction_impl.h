#ifndef FP2_DSS_ANGLE_IMPLEMENTATION
#error "Private Capon implementation: compile dss_angle.c instead"
#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(multiply)
#endif
static inline Fp2DssComplexImRe multiply(Fp2DssComplexImRe left, Fp2DssComplexImRe right) {
    return (Fp2DssComplexImRe){
        .imaginary = left.real * right.imaginary + left.imaginary * right.real,
        .real = left.real * right.real - left.imaginary * right.imaginary,
    };
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_capon_weights, "--opt_for_speed=2")
#endif
void fp2_dss_capon_weights(const Fp2DssComplexImRe *restrict inverse_covariance,
                           const Fp2DssComplexImRe *restrict azimuth_steering,
                           const Fp2DssComplexImRe *restrict elevation_steering, uint8_t antenna_count,
                           Fp2DssComplexImRe *restrict steering, Fp2DssAntennaWeight *restrict weights) {
    for (size_t antenna = 0; antenna < antenna_count; ++antenna) {
        steering[antenna] = multiply(azimuth_steering[antenna], elevation_steering[antenna]);
    }

    const Fp2DssComplexImRe *diagonal = inverse_covariance;
    for (size_t row = 0; row < antenna_count; ++row) {
        // The native loops seed from the diagonal before adding either triangle.
        Fp2DssComplexImRe weight = multiply(*diagonal, steering[row]);
        size_t lower_index = row;
        for (size_t column = 0; column < row; ++column) {
            const Fp2DssComplexImRe entry = inverse_covariance[lower_index];
            const Fp2DssComplexImRe direction = steering[column];
            const float real = direction.imaginary * entry.imaginary + direction.real * entry.real;
            const float imaginary = entry.real * direction.imaginary - entry.imaginary * direction.real;
            weight.real = real + weight.real;
            weight.imaginary = imaginary + weight.imaginary;
            lower_index += antenna_count - column - 1;
        }
        for (size_t column = row + 1; column < antenna_count; ++column) {
            const Fp2DssComplexImRe term = multiply(diagonal[column - row], steering[column]);
            weight.real = term.real + weight.real;
            weight.imaginary = term.imaginary + weight.imaginary;
        }
        weights[row] = weight;
        diagonal += antenna_count - row;
    }
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(estimate_direction, "--opt_for_speed=2")
#endif
static bool estimate_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                               const Fp2DssComplexImRe *packed, const Fp2DssComplexImRe *azimuth,
                               const Fp2DssComplexImRe *elevation, uint16_t elevation_count,
                               bool inverted, float *spectrum, Fp2DssAntennaWeight *weights,
                               Fp2DssDirection *direction, bool sleep) {
    if (elevation_count < 2) {
        return false;
    }

    const size_t count = FP2_DSS_HEATMAP_ANTENNAS;
    const float half_trace = sleep ? sleep_covariance_half_trace(packed) : covariance_half_trace(packed);
#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
    const bool finite_packed = finite_complex(packed, 78);
#endif
    Fp2DssComplexImRe steering[4 * FP2_DSS_HEATMAP_ANTENNAS];
    uint16_t peak = 0;
    float maximum = 0.0f;
    const Fp2DssComplexImRe *row = elevation;
    uint16_t bin = 0;
#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
    for (; (unsigned)bin + 4 <= elevation_count; bin += 4, row += 4 * count) {
        // Keep the angle-major operation order, including NaN
        // payloads. At small speed settings, % count calls the RTS remainder
        // routine and prevents this loop from being software-pipelined.
        unsigned source = 0;
        for (size_t antenna = 0; antenna < 4 * count; ++antenna) {
            steering[antenna] = multiply(azimuth[source], row[antenna]);
            // The unsigned mask resets the index after antenna 11.
            source = (source + 1) & -(unsigned)(source != count - 1);
        }
        float powers[4];
        angle_power_four(packed, steering, half_trace, inverted, finite_packed, powers);
        for (unsigned i = 0; i < 4; ++i) {
            spectrum[bin + i] = powers[i];
            if (powers[i] > maximum) {
                maximum = powers[i];
                peak = bin + i;
            }
        }
    }
#endif
    for (; bin < elevation_count; ++bin, row += count) {
        for (size_t antenna = 0; antenna < count; ++antenna) {
            steering[antenna] = multiply(azimuth[antenna], row[antenna]);
        }
        const float power = angle_power(packed, steering, half_trace, inverted);
        spectrum[bin] = power;
        if (power > maximum) {
            maximum = power;
            peak = bin;
        }
    }

    fp2_dss_capon_weights(packed, azimuth, elevation + peak * count, count, steering, weights);
    if (!fp2_dss_project_fine_peak(grid, coarse_angle, spectrum, elevation_count, peak, direction)) {
        return false;
    }
    direction->peak = maximum;
    return true;
}

bool fp2_dss_estimate_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                               const Fp2DssComplexImRe *packed, const Fp2DssComplexImRe *azimuth,
                               const Fp2DssComplexImRe *elevation, uint16_t elevation_count,
                               bool inverted, float *spectrum, Fp2DssAntennaWeight *weights,
                               Fp2DssDirection *direction) {
    return estimate_direction(grid, coarse_angle, packed, azimuth, elevation, elevation_count,
                              inverted, spectrum, weights, direction, false);
}

bool fp2_dss_estimate_sleep_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse_angle,
                                     const Fp2DssComplexImRe *packed, const Fp2DssComplexImRe *azimuth,
                                     const Fp2DssComplexImRe *elevation, uint16_t elevation_count,
                                     float *spectrum, Fp2DssAntennaWeight *weights,
                                     Fp2DssDirection *direction) {
    return estimate_direction(grid, coarse_angle, packed, azimuth, elevation, elevation_count,
                              true, spectrum, weights, direction, true);
}
