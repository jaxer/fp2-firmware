#ifndef FP2_MSS_SLEEP_ACQUISITION_H
#define FP2_MSS_SLEEP_ACQUISITION_H

#include "mss_sleep_rf.h"

enum {
    FP2_MSS_SLEEP_ADC_REGISTERS = 0x50000400,
    FP2_MSS_SLEEP_ADC_BUFFER = 0x52000000,
    FP2_MSS_SLEEP_HWA_PARAMETERS = 0x50080000,
    FP2_MSS_SLEEP_HWA_REGISTERS = 0x50080800,
    FP2_MSS_SLEEP_HWA_WINDOW_RAM = 0x50081000,
    FP2_MSS_SLEEP_HWA_MEMORY = 0x52030000,
    FP2_MSS_SLEEP_RX_CHANNELS = 4,
    FP2_MSS_SLEEP_RANGE_BINS = 128,
    FP2_MSS_SLEEP_CHIRPS_PER_FRAME = FP2_MSS_SLEEP_CHIRPS * FP2_MSS_SLEEP_LOOPS,
    FP2_MSS_SLEEP_RANGE_WINDOW_SIZE = (FP2_MSS_SLEEP_ADC_SAMPLES + 1) / 2,
};

typedef struct {
    int16_t imaginary;
    int16_t real;
} Fp2MssSleepAcquisitionSample;

typedef Fp2MssSleepAcquisitionSample
    Fp2MssSleepAdcChirp[FP2_MSS_SLEEP_RX_CHANNELS][FP2_MSS_SLEEP_ADC_SAMPLES];

// Each range contains the three physical chirps in transmission order for
// each loop. Chirps 0 and 2 carry the two BPM phases and chirp 1 carries TX1.
typedef Fp2MssSleepAcquisitionSample
    Fp2MssSleepRangeCube[FP2_MSS_SLEEP_RANGE_BINS]
                        [FP2_MSS_SLEEP_CHIRPS_PER_FRAME][FP2_MSS_SLEEP_RX_CHANNELS];

typedef struct {
    uint32_t source;
    uint32_t destination;
    uint16_t a_count;
    uint16_t b_count;
    uint16_t c_count;
    // Software descriptor, never a wire format. Keep each pair of halfword
    // strides word-aligned so the ARM compiler can combine accesses safely.
    uint16_t reserved;
    int16_t source_b_index;
    int16_t destination_b_index;
    int16_t source_c_index;
    int16_t destination_c_index;
    uint16_t shadow_parameter;
    uint8_t channel;
} Fp2MssSleepRangeTransfer;

typedef struct {
    Fp2MssSleepRangeTransfer adc;
    Fp2MssSleepRangeTransfer output[2];
} Fp2MssSleepRangeTransfers;

#ifdef FP2_RADAR_BENCH
extern uint32_t fp2_mss_sleep_adc_before_open[2];
#endif

// Open the ADCBUF on DFE input in chirp mode, with one chirp per bank.
void fp2_mss_sleep_open_adcbuf(volatile uint32_t *registers);

// Apply the four-channel ADCBUF setup to an opened radar front end.
// The base is FP2_MSS_SLEEP_ADC_REGISTERS on the MSS.
void fp2_mss_sleep_configure_adcbuf(volatile uint32_t *registers);

// Open the accelerator before programming its range parameters. SOC and HWA
// reset/enable are separate from configuring a transform or arming a frame.
void fp2_mss_sleep_open_range_hwa(volatile uint32_t *dss_registers,
    volatile uint32_t *registers, volatile uint32_t *parameters);

// Reset the idle HWA, load the window, and configure its four ping/pong sets.
// The accelerator stays idle while the caller configures EDMA and frame triggers.
void fp2_mss_sleep_configure_range_hwa(volatile uint32_t *registers,
                                        volatile uint32_t *parameters, volatile uint32_t *window_ram);

// Build the AB-synchronized descriptors for ADC to HWA and HWA to the
// format 2 radar cube. Supply the addresses as visible to EDMA.
void fp2_mss_sleep_range_transfers(Fp2MssSleepRangeTransfers *transfers,
                                    uint32_t adc, uint32_t hwa_memory, uint32_t cube);

// The HWA mirrors this Blackman window's first half to obtain all 96 taps.
void fp2_mss_sleep_range_window(uint32_t output[FP2_MSS_SLEEP_RANGE_WINDOW_SIZE]);

#endif
