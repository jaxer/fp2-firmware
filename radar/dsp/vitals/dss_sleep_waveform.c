#include "dss_sleep_waveform.h"

#include "dss_sleep_phase.h"

void fp2_dss_sleep_waveforms(Fp2DssSleepFilters *filters, uint32_t *zero_pair,
                              const Fp2DssComplexImRe *iq, size_t stride,
                              Fp2DssComplex breathing[FP2_DSS_SLEEP_FFT_SIZE],
                              Fp2DssComplex heartbeat[FP2_DSS_SLEEP_FFT_SIZE]) {
    fp2_dss_sleep_filter_begin_bin(filters);
    for (size_t sample = 0; sample < FP2_DSS_SLEEP_FFT_SIZE; ++sample) {
        breathing[sample] = (Fp2DssComplex){0};
        heartbeat[sample] = (Fp2DssComplex){0};
    }

    float previous_phase = fp2_dss_sleep_phase(iq->imaginary, iq->real, zero_pair);
    float previous_unwrapped = previous_phase;
    float correction = 0.0f;
    for (size_t sample = 1; sample < FP2_DSS_SLEEP_SLOW_TIME_SAMPLES; ++sample) {
        iq += stride;
        const float phase = fp2_dss_sleep_phase(iq->imaginary, iq->real, zero_pair);
        const float unwrapped = fp2_dss_sleep_unwrap(phase, previous_phase, &correction);
        // The first input pair seeds the phase. The first difference starts
        // at output pair zero, in lane 1 of each complex FFT input.
        fp2_dss_sleep_filter(filters, unwrapped - previous_unwrapped,
                              &breathing[sample - 1].imaginary, &heartbeat[sample - 1].imaginary);
        previous_phase = phase;
        previous_unwrapped = unwrapped;
    }
}
