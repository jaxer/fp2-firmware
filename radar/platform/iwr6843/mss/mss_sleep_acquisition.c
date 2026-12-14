#include "mss_sleep_acquisition.h"

#include <math.h>
#include <stddef.h>

enum {
    ADC_BUFFER_INPUT_SELECT = 0x260 / 4,
    ADC_BUFFER_TEST_INPUT_BIT = 17,
    ADC_BUFFER_CONTINUOUS_BIT = 13,
    ADC_BUFFER_CONFIG = 0x33c / 4,
    ADC_BUFFER_OFFSET = 0x340 / 4,
    ADC_BUFFER_CHIRP_THRESHOLD = 0x348 / 4,
    ADC_BUFFER_RX_ENABLE_BIT = 6,
    ADC_BUFFER_OFFSET_UNIT = 16,
    HWA_CONTROL = 0,
    SOC_HWA_ENABLE = 0x240 / 4,
    SOC_HWA_ENABLE_MASK = 7u << 6,
    HWA_OPEN_CONTROL = 8,
    HWA_RESET_MASK = 7u << 4,
    HWA_PARAMETER_SETS = 16,
    HWA_RAM_SELECT = 0x18 / 4,
    HWA_CPU_DONE_ENABLE = 1u << 7,
    HWA_DMA_DONE_ENABLE = 1u << 8,
    HWA_DONE_DMA_CHANNEL_MASK = 0xfu << 9,
    HWA_PARAMETER_WORDS = 8,
    HWA_INPUT_SCALE = 8,
    HWA_OUTPUT_SCALE = 2,
    HWA_SIGNED_COUNT = 1u << 14,
    HWA_FFT_LENGTH_LOG2 = 7,
    HWA_BANK_BYTES = 0x4000,
    RX_CHIRP_BYTES = FP2_MSS_SLEEP_ADC_SAMPLES * sizeof(Fp2MssSleepAcquisitionSample),
    RANGE_BIN_BYTES = FP2_MSS_SLEEP_RX_CHANNELS * sizeof(Fp2MssSleepAcquisitionSample),
    RANGE_CUBE_ROW_BYTES = RANGE_BIN_BYTES * FP2_MSS_SLEEP_CHIRPS_PER_FRAME,
};

_Static_assert(sizeof(Fp2MssSleepAcquisitionSample) == 4, "Acquisition sample width");
_Static_assert(sizeof(Fp2MssSleepRangeCube) == 0x48000, "Radar cube size");
_Static_assert(sizeof(Fp2MssSleepRangeTransfer) == 28, "Descriptor padding must not grow the stack");
_Static_assert(offsetof(Fp2MssSleepRangeTransfer, source_b_index) % 4 == 0,
               "Paired stride accesses must be word-aligned");
_Static_assert(offsetof(Fp2MssSleepRangeTransfer, source_c_index) % 4 == 0,
               "Paired stride accesses must be word-aligned");

void fp2_mss_sleep_open_range_hwa(volatile uint32_t *dss_registers,
    volatile uint32_t *registers, volatile uint32_t *parameters) {
    // Enable the SoC path, pulse reset, install the idle control preset, then
    // clear all parameter sets. Range configuration preserves that preset;
    // starting from bare reset registers is insufficient.
    dss_registers[SOC_HWA_ENABLE] = (dss_registers[SOC_HWA_ENABLE] & ~SOC_HWA_ENABLE_MASK) |
                                   SOC_HWA_ENABLE_MASK;
    registers[HWA_CONTROL] = 0;
    registers[HWA_CONTROL] |= HWA_RESET_MASK;
    registers[HWA_CONTROL] &= ~HWA_RESET_MASK;
    registers[HWA_CONTROL] = HWA_OPEN_CONTROL;
    for (unsigned i=0;i<HWA_PARAMETER_SETS*HWA_PARAMETER_WORDS;++i) parameters[i]=0;
}

#ifdef FP2_RADAR_BENCH
uint32_t fp2_mss_sleep_adc_before_open[2];
#endif

void fp2_mss_sleep_open_adcbuf(volatile uint32_t *registers) {
#ifdef FP2_RADAR_BENCH
    fp2_mss_sleep_adc_before_open[0]=registers[ADC_BUFFER_INPUT_SELECT];
    fp2_mss_sleep_adc_before_open[1]=registers[ADC_BUFFER_CONFIG];
#endif
    // ADCBuf_open is separate from the later format/channel controls. Force
    // real DFE input and chirp mode even after a prior HIL/continuous session.
    registers[ADC_BUFFER_INPUT_SELECT] &= ~(1u << ADC_BUFFER_TEST_INPUT_BIT);
    registers[ADC_BUFFER_CONFIG] &= ~(1u << ADC_BUFFER_CONTINUOUS_BIT);
    registers[ADC_BUFFER_CHIRP_THRESHOLD] &= ~(0x1fu << 16);
    registers[ADC_BUFFER_CHIRP_THRESHOLD] &= ~(0x1fu << 21);
}

void fp2_mss_sleep_configure_adcbuf(volatile uint32_t *registers) {
    for (unsigned rx = 0; rx < FP2_MSS_SLEEP_RX_CHANNELS; ++rx) {
        registers[ADC_BUFFER_CONFIG] &= ~(1u << (ADC_BUFFER_RX_ENABLE_BIT + rx));
    }

    // Complex16 samples with Q in the low halfword, grouped by Rx channel.
    registers[ADC_BUFFER_CONFIG] &= ~(1u << 2);
    registers[ADC_BUFFER_CONFIG] |= 1u << 5;
    registers[ADC_BUFFER_CONFIG] |= 1u << 12;

    for (unsigned rx = 0; rx < FP2_MSS_SLEEP_RX_CHANNELS; ++rx) {
        registers[ADC_BUFFER_CONFIG] |= 1u << (ADC_BUFFER_RX_ENABLE_BIT + rx);
        const unsigned register_index = ADC_BUFFER_OFFSET + rx / 2;
        const unsigned shift = 16 * (rx % 2);
        const uint32_t offset = rx * RX_CHIRP_BYTES / ADC_BUFFER_OFFSET_UNIT;
        registers[register_index] = (registers[register_index] & ~(0x7ffu << shift)) | (offset << shift);
    }

    // Both thresholds store the chirps per event minus one.
    registers[ADC_BUFFER_CHIRP_THRESHOLD] &= ~(0x1fu << 16);
    registers[ADC_BUFFER_CHIRP_THRESHOLD] &= ~(0x1fu << 21);
}

void fp2_mss_sleep_configure_range_hwa(volatile uint32_t *registers,
                                        volatile uint32_t *parameters, volatile uint32_t *window_ram) {
    registers[HWA_CONTROL] &= ~7u;
    registers[HWA_CONTROL] |= 7u << 4;
    registers[HWA_CONTROL] &= ~(7u << 4);
    registers[HWA_RAM_SELECT] &= ~(1u << 24);
    uint32_t window[FP2_MSS_SLEEP_RANGE_WINDOW_SIZE];
    fp2_mss_sleep_range_window(window);
    for (unsigned i = 0; i < FP2_MSS_SLEEP_RANGE_WINDOW_SIZE; ++i) {
        window_ram[i] = window[i];
    }
    registers[HWA_RAM_SELECT] &= ~(1u << 24);

    for (unsigned set = 0; set < 4; ++set) {
        parameters[set * HWA_PARAMETER_WORDS] &= ~HWA_CPU_DONE_ENABLE;
        parameters[set * HWA_PARAMETER_WORDS] &= ~HWA_DMA_DONE_ENABLE;
    }

    for (unsigned bank = 0; bank < 2; ++bank) {
        volatile uint32_t *wait = parameters + (2 * bank) * HWA_PARAMETER_WORDS;
        volatile uint32_t *fft = wait + HWA_PARAMETER_WORDS;
        // The input DMA triggers a dummy set, followed by the windowed FFT.
        // FFT completion signals output DMA through HWA channel 0 or 1.
        wait[0] = (wait[0] & HWA_DONE_DMA_CHANNEL_MASK) | 0x00600003u | (bank << 4);
        for (unsigned word = 1; word < HWA_PARAMETER_WORDS; ++word) {
            wait[word] = 0;
        }

        const uint32_t source_offset = bank * HWA_BANK_BYTES;
        const uint32_t destination_offset = (bank + 2) * HWA_BANK_BYTES;
        fft[0] = (fft[0] & HWA_DONE_DMA_CHANNEL_MASK) | 0xc00bu | (bank << 4);
        fft[1] = (destination_offset << 16) | source_offset;
        fft[2] = ((HWA_SIGNED_COUNT | (FP2_MSS_SLEEP_RANGE_BINS - 1)) << 16) |
                 (HWA_SIGNED_COUNT | (FP2_MSS_SLEEP_ADC_SAMPLES - 1));
        fft[3] = (RANGE_BIN_BYTES << 16) | sizeof(Fp2MssSleepAcquisitionSample);
        fft[4] = (sizeof(Fp2MssSleepAcquisitionSample) << 16) | RX_CHIRP_BYTES;
        fft[5] = (HWA_OUTPUT_SCALE << 16) | (HWA_INPUT_SCALE << 12) | (FP2_MSS_SLEEP_RX_CHANNELS - 1);
        fft[6] = 0x40u | (HWA_FFT_LENGTH_LOG2 << 2);
        fft[7] = 0;
        fft[0] = (fft[0] & ~HWA_DONE_DMA_CHANNEL_MASK) | (bank << 9);
        fft[0] |= HWA_DMA_DONE_ENABLE;
    }
}

void fp2_mss_sleep_range_transfers(Fp2MssSleepRangeTransfers *transfers,
                                    uint32_t adc, uint32_t hwa_memory, uint32_t cube) {
    transfers->adc = (Fp2MssSleepRangeTransfer){
        .source = adc,
        .destination = hwa_memory,
        .a_count = RX_CHIRP_BYTES,
        .b_count = FP2_MSS_SLEEP_RX_CHANNELS,
        .c_count = 2,
        .source_b_index = RX_CHIRP_BYTES,
        .destination_b_index = RX_CHIRP_BYTES,
        .destination_c_index = HWA_BANK_BYTES,
        .shadow_parameter = 64,
        .channel = 9,
    };
    for (unsigned bank = 0; bank < 2; ++bank) {
        transfers->output[bank] = (Fp2MssSleepRangeTransfer){
            .source = hwa_memory + (bank + 2) * HWA_BANK_BYTES,
            .destination = cube + bank * RANGE_BIN_BYTES,
            .a_count = RANGE_BIN_BYTES,
            .b_count = FP2_MSS_SLEEP_RANGE_BINS,
            .c_count = FP2_MSS_SLEEP_CHIRPS_PER_FRAME / 2,
            .source_b_index = RANGE_BIN_BYTES,
            .destination_b_index = RANGE_CUBE_ROW_BYTES,
            .destination_c_index = 2 * RANGE_BIN_BYTES,
            .shadow_parameter = 66 + bank,
            .channel = 17 + bank,
        };
    }
}

void fp2_mss_sleep_range_window(uint32_t output[FP2_MSS_SLEEP_RANGE_WINDOW_SIZE]) {
    const uint32_t unity = 1u << 17;
    const float increment = (float)(0x1.921fb54442c46p+2 / (FP2_MSS_SLEEP_ADC_SAMPLES - 1));
    for (unsigned i = 0; i < FP2_MSS_SLEEP_RANGE_WINDOW_SIZE; ++i) {
        const float angle = increment * (float)i;
        const float double_angle = (increment + increment) * (float)i;
        const double window = (double)0.42f - 0.5 * cos((double)angle) + (double)0.08f * cos((double)double_angle);
        const uint32_t tap = (uint32_t)(0.5 + unity * window);
        output[i] = tap < unity ? tap : unity - 1;
    }
}
