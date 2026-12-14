#ifndef FP2_DSS_ANGLE_IMPLEMENTATION
#error "Private Capon implementation: compile dss_angle.c instead"
#endif

static void load_diagonal(Fp2DssComplexImRe *matrix, size_t count, float loading) {
    float trace = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        trace += matrix[i * (count + 1)].real;
    }
    float scale;
    switch (count) {
        case 4: scale = 0.25f; break;
        case 8: scale = 0.125f; break;
        case 12: scale = 0x1.555556p-4f; break;
        default: scale = reciprocal_estimate((float)count); break;
    }
    const float offset = (trace * scale) * loading;
    for (size_t i = 0; i < count; ++i) {
        matrix[i * (count + 1)].real += offset;
    }
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(factor_covariance, "--opt_for_speed=0")
#pragma FUNC_CANNOT_INLINE(factor_covariance)
#endif
static void factor_covariance(Fp2DssComplexImRe *matrix, size_t count) {
    for (size_t pivot = 0; pivot < count; ++pivot) {
        Fp2DssComplexImRe *factor = matrix + pivot * count;
        const float scale = refined_inverse_sqrt(factor[pivot].real);
        for (size_t column = pivot; column < count; ++column) {
            factor[column].real *= scale;
            factor[column].imaginary *= scale;
        }
        for (size_t column = pivot + 1; column < count; ++column) {
            const Fp2DssComplexImRe *restrict source = factor;
            const Fp2DssComplexImRe b = source[column];
            Fp2DssComplexImRe *restrict entries = matrix + (pivot + 1) * count + column;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
            for (size_t row = pivot + 1; row <= column; ++row, entries += count) {
                const Fp2DssComplexImRe a = source[row];
                Fp2DssComplexImRe *entry = entries;
                entry->real -= a.imaginary * b.imaginary + a.real * b.real;
                entry->imaginary -= a.real * b.imaginary - a.imaginary * b.real;
            }
        }
    }
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(normalize_covariance, "--opt_for_speed=0")
#pragma FUNC_CANNOT_INLINE(normalize_covariance)
#endif
static void normalize_covariance(Fp2DssComplexImRe *matrix, size_t count) {
#if defined(__TI_COMPILER_VERSION__)
    _nassert(count >= 4 && count <= 254 && (count & 1u) == 0);
#endif
    for (size_t row = 0; row < count; ++row) {
        Fp2DssComplexImRe *factor = matrix + row * count;
        const float reciprocal = refined_reciprocal(factor[row].real);
        factor[row] = (Fp2DssComplexImRe){.real = reciprocal};
        for (size_t column = 0; column < count; ++column) {
            factor[column].real *= reciprocal;
            factor[column].imaginary *= reciprocal;
        }
    }
}

#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
static bool finite_complex(const Fp2DssComplexImRe *values, unsigned count);

// Row/column pairs for a packed 12-by-12 upper triangle (78 bytes).
static const uint8_t factor_pairs[78] = {
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x11,
    0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x22, 0x23, 0x24,
    0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38,
    0x39, 0x3a, 0x3b, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x4b, 0x55, 0x56,
    0x57, 0x58, 0x59, 0x5a, 0x5b, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x6b, 0x77, 0x78,
    0x79, 0x7a, 0x7b, 0x88, 0x89, 0x8a, 0x8b, 0x99, 0x9a, 0x9b, 0xaa, 0xab, 0xbb,
};

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(factor_covariance_twelve, "--opt_for_speed=0")
#endif
static bool factor_covariance_twelve(Fp2DssComplexImRe *restrict matrix,
                                     Fp2DssComplexImRe *restrict scratch) {
    unsigned offset = 0, exceptional = 0;
    for (unsigned row = 0; row < 12; ++row) {
        for (unsigned column = row; column < 12; ++column) {
#if defined(__TI_COMPILER_VERSION__)
            const double value = _amemd8_const(matrix + row * 12 + column);
            _amemd8(scratch + offset++) = value;
            const unsigned exponents = _packh2(_ftoi(_hif(value)), _ftoi(_lof(value))) & 0x7f807f80u;
            exceptional |= _cmpeq2(exponents, 0x7f807f80u);
#else
            const Fp2DssComplexImRe value = matrix[row * 12 + column];
            union { float value; uint32_t bits; } real = {.value = value.real};
            union { float value; uint32_t bits; } imaginary = {.value = value.imaginary};
            exceptional |= (real.bits & 0x7f800000u) == 0x7f800000u;
            exceptional |= (imaginary.bits & 0x7f800000u) == 0x7f800000u;
            scratch[offset++] = value;
#endif
        }
    }
    if (exceptional) {
        return false;
    }
    offset = 0;
    for (unsigned pivot = 0; pivot < 12; ++pivot) {
        const unsigned next = offset + 12 - pivot;
        Fp2DssComplexImRe *factor = scratch + offset;
        const float scale = refined_inverse_sqrt(factor[0].real);
        for (unsigned column = 0; column < 12 - pivot; ++column) {
#if defined(__TI_COMPILER_VERSION__)
            const double value = _amemd8_const(factor + column);
            _amemd8(factor + column) = _ftod(_hif(value) * scale, _lof(value) * scale);
#else
            factor[column].real *= scale;
            factor[column].imaginary *= scale;
#endif
        }
        {
            // Prefix coefficients are read-only while the entire trailing
            // triangle is updated by one contiguous, independent loop.
            const Fp2DssComplexImRe *restrict source = factor - pivot;
            Fp2DssComplexImRe *restrict output = scratch + next;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
            for (unsigned index = next; index < 78; ++index, ++output) {
                const unsigned pair = factor_pairs[index];
#if defined(__TI_COMPILER_VERSION__)
                const double a = _amemd8_const(source + (pair >> 4));
                const double b = _amemd8_const(source + (pair & 15));
                const double value = _amemd8_const(output);
                const float real = _hif(value) - (_lof(a) * _lof(b) + _hif(a) * _hif(b));
                const float imaginary = _lof(value) - (_hif(a) * _lof(b) - _lof(a) * _hif(b));
                _amemd8(output) = _ftod(real, imaginary);
#else
                const Fp2DssComplexImRe a = source[pair >> 4], b = source[pair & 15];
                output->real -= a.imaginary * b.imaginary + a.real * b.real;
                output->imaginary -= a.real * b.imaginary - a.imaginary * b.real;
#endif
            }
        }
        offset = next;
    }
    offset = 0;
    for (unsigned row = 0; row < 12; ++row) {
        for (unsigned column = row; column < 12; ++column) {
#if defined(__TI_COMPILER_VERSION__)
            _amemd8(matrix + row * 12 + column) = _amemd8_const(scratch + offset++);
#else
            matrix[row * 12 + column] = scratch[offset++];
#endif
        }
    }
    return true;
}
#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(solve_covariance, "--opt_for_speed=0")
#pragma FUNC_CANNOT_INLINE(solve_covariance)
#endif
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_CANNOT_INLINE(solve_inverse_entry)
#pragma FUNCTION_OPTIONS(solve_inverse_entry, "--opt_for_speed=0")
#endif
static void solve_inverse_entry(const Fp2DssComplexImRe *restrict matrix,
                               Fp2DssComplexImRe *restrict inverse, size_t count, size_t row, size_t column) {
    const Fp2DssComplexImRe *factor = matrix + row * count;
#ifdef FP2_DSS_REPLAY_TI_SLEEP
    // Linked cl6x solve_inverse_entry accumulates into zero in the ii=4
    // loop and adds the factor diagonal once in its epilogue.
    float real = 0.0f, imaginary = 0.0f;
#else
    float real = row == column ? factor[row].real : 0.0f;
    float imaginary = row == column ? factor[row].imaginary : 0.0f;
#endif
    const Fp2DssComplexImRe *known = inverse + (row + 1) * count + column;
    for (unsigned k = row + 1; k < count; ++k, known += count) {
        const Fp2DssComplexImRe a = *known, coefficient = factor[k];
#ifdef __TMS320C6X__
        real -= a.imaginary * coefficient.imaginary + a.real * coefficient.real;
#else
        // A negative pivot can leave both products NaN. Conjugation flips
        // the imaginary sign. Match the replay's real-first NaN propagation
        // even when the host compiler emits scalar adds instead of SIMD.
        real -= a.real * coefficient.real + a.imaginary * coefficient.imaginary;
#endif
        imaginary -= coefficient.real * a.imaginary - coefficient.imaginary * a.real;
    }
#ifdef FP2_DSS_REPLAY_TI_SLEEP
    if (row == column) {
        real += factor[row].real;
        imaginary += factor[row].imaginary;
    }
#endif
    inverse[row * count + column] = (Fp2DssComplexImRe){.real = real, .imaginary = imaginary};
    if (row != column) {
        inverse[column * count + row] = (Fp2DssComplexImRe){.real = real, .imaginary = -imaginary};
    }
}

static void solve_covariance(const Fp2DssComplexImRe *restrict matrix, size_t count,
                             Fp2DssComplexImRe *restrict inverse) {
    for (size_t column = count; column-- > 0;) {
        for (size_t row = column + 1; row-- > 0;) {
            solve_inverse_entry(matrix, inverse, count, row, column);
        }
    }
}

#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(solve_covariance_twelve, "--opt_for_speed=2")
#pragma FUNC_CANNOT_INLINE(solve_covariance_twelve)
#endif
static void solve_covariance_twelve(const Fp2DssComplexImRe *restrict matrix,
                                    Fp2DssComplexImRe *restrict inverse) {
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
    for (unsigned end = 12; end > 0; end -= 2) {
        const unsigned column = end - 1, second = end - 2;
        // These entries establish all dependencies before the paired sums.
        solve_inverse_entry(matrix, inverse, 12, column, column);
        solve_inverse_entry(matrix, inverse, 12, second, column);
        solve_inverse_entry(matrix, inverse, 12, second, second);
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#endif
        for (unsigned row = second; row-- > 0;) {
            float real0 = 0.0f, imaginary0 = 0.0f, real1 = 0.0f, imaginary1 = 0.0f;
            const Fp2DssComplexImRe *coefficient = matrix + row * 12 + row + 1;
            const Fp2DssComplexImRe *known = inverse + (row + 1) * 12 + column;
#if defined(__TI_COMPILER_VERSION__)
#pragma UNROLL(1)
#pragma MUST_ITERATE(2, 11, 1)
#endif
            for (unsigned k = row + 1; k < 12; ++k, ++coefficient, known += 12) {
#if defined(__TI_COMPILER_VERSION__)
                const double a = _amemd8_const(known), b = _amemd8_const(known - 1);
                const double c = _amemd8_const(coefficient);
                real0 -= _lof(a) * _lof(c) + _hif(a) * _hif(c);
                imaginary0 -= _hif(c) * _lof(a) - _lof(c) * _hif(a);
                real1 -= _lof(b) * _lof(c) + _hif(b) * _hif(c);
                imaginary1 -= _hif(c) * _lof(b) - _lof(c) * _hif(b);
#else
                const Fp2DssComplexImRe a = known[0], b = known[-1], c = *coefficient;
                real0 -= a.imaginary * c.imaginary + a.real * c.real;
                imaginary0 -= c.real * a.imaginary - c.imaginary * a.real;
                real1 -= b.imaginary * c.imaginary + b.real * c.real;
                imaginary1 -= c.real * b.imaginary - c.imaginary * b.real;
#endif
            }
            inverse[row * 12 + column] = (Fp2DssComplexImRe){.real = real0, .imaginary = imaginary0};
            inverse[column * 12 + row] = (Fp2DssComplexImRe){.real = real0, .imaginary = -imaginary0};
            inverse[row * 12 + second] = (Fp2DssComplexImRe){.real = real1, .imaginary = imaginary1};
            inverse[second * 12 + row] = (Fp2DssComplexImRe){.real = real1, .imaginary = -imaginary1};
        }
    }
}
#endif

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNCTION_OPTIONS(fp2_dss_pack_covariance, "--opt_for_speed=0")
#pragma FUNC_CANNOT_INLINE(fp2_dss_pack_covariance)
#endif
bool fp2_dss_pack_covariance(Fp2DssComplexImRe *restrict matrix, uint8_t antenna_count,
                             float loading, Fp2DssComplexImRe *restrict inverse_workspace,
                             Fp2DssComplexImRe *restrict packed) {
    const Fp2DssComplexImRe *output = matrix;
    if (inverse_workspace != NULL) {
        if (antenna_count < 4 || antenna_count % 2 != 0) {
            return false;
        }
        load_diagonal(matrix, antenna_count, loading);
#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
        bool packed_twelve = false;
        if (antenna_count == 12 && (((uintptr_t)matrix | (uintptr_t)inverse_workspace) & 7u) == 0) {
            packed_twelve = factor_covariance_twelve(matrix, inverse_workspace);
        }
        if (!packed_twelve) {
            factor_covariance(matrix, antenna_count);
        }
#else
        factor_covariance(matrix, antenna_count);
#endif
        normalize_covariance(matrix, antenna_count);
#if defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__)
        if (packed_twelve && finite_complex(matrix, 144)) {
            solve_covariance_twelve(matrix, inverse_workspace);
        } else {
            solve_covariance(matrix, antenna_count, inverse_workspace);
        }
#else
        solve_covariance(matrix, antenna_count, inverse_workspace);
#endif
        output = inverse_workspace;
    }
    for (size_t row = 0; row < antenna_count; ++row) {
        for (size_t column = row; column < antenna_count; ++column) {
            *packed++ = output[row * antenna_count + column];
        }
    }
    return true;
}
