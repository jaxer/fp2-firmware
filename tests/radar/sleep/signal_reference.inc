// Reference signal stage without timing taps; the instrumented firmware stage must match it bit for bit.
#include "dss_sleep_signal.h"

enum { FFT_SIZE = FP2_DSS_SLEEP_FFT_SIZE, ANTENNAS = FP2_DSS_SLEEP_SIGNAL_ANTENNAS };

bool fp2_dss_sleep_signal_init(Fp2DssSleepSignalWorkspace *workspace) {
    if (workspace == NULL || !fp2_dss_doppler_twiddles(FFT_SIZE, workspace->coefficients, FFT_SIZE)) {
        return false;
    }
    workspace->zero_pair = 0;
    fp2_dss_sleep_filter_reset(&workspace->filters);
    return true;
}

void fp2_dss_sleep_signal(Fp2DssSleepSignalWorkspace *workspace,
                           const Fp2DssComplexImRe iq[FP2_DSS_SLEEP_SIGNAL_IQ_PAIRS],
                           Fp2DssSleepSignal *signal) {
    for (size_t bin = 0; bin < FP2_DSS_SLEEP_BREATHING_BINS; ++bin) {
        workspace->breathing_sum[bin] = (Fp2DssComplex){0};
    }
    for (size_t bin = 0; bin < FP2_DSS_SLEEP_HEARTBEAT_BINS; ++bin) {
        workspace->heartbeat_sum[bin] = (Fp2DssComplex){0};
    }

    for (size_t antenna = 0; antenna < ANTENNAS; ++antenna) {
        for (size_t range = 0; range < FP2_DSS_SLEEP_SIGNAL_RANGES; ++range) {
            const Fp2DssComplexImRe *cell = iq + range * ANTENNAS + antenna;
            fp2_dss_sleep_waveforms(&workspace->filters, &workspace->zero_pair,
                                     cell, FP2_DSS_SLEEP_SIGNAL_CELLS,
                                     workspace->breathing, workspace->heartbeat);
            if (antenna == 0 && range == 2) {
                for (size_t index = 0; index < FP2_DSS_SLEEP_DIAGNOSTIC_SAMPLES; ++index) {
                    const size_t sample = 255 + 3 * index;
                    signal->heartbeat_trace[index] = workspace->heartbeat[sample].imaginary;
                    signal->breathing_trace[index] = workspace->breathing[sample].imaginary;
                }
            }
            fp2_dss_doppler_fft(workspace->breathing, FFT_SIZE, workspace->coefficients, workspace->fft);
            fp2_dss_sleep_spectrum_add(workspace->breathing_sum, workspace->fft, FP2_DSS_SLEEP_BREATHING_BINS);
            fp2_dss_doppler_fft(workspace->heartbeat, FFT_SIZE, workspace->coefficients, workspace->fft);
            fp2_dss_sleep_spectrum_add(workspace->heartbeat_sum, workspace->fft, FP2_DSS_SLEEP_HEARTBEAT_BINS);
        }
    }
    fp2_dss_sleep_spectrum_power(workspace->breathing_sum, signal->breathing_power, FP2_DSS_SLEEP_BREATHING_BINS);
    fp2_dss_sleep_spectrum_power(workspace->heartbeat_sum, signal->heartbeat_power, FP2_DSS_SLEEP_HEARTBEAT_BINS);
}
