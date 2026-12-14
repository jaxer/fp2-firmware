#ifndef FP2_RADAR_DSS_ADC_H
#define FP2_RADAR_DSS_ADC_H

#include "dss_cube.h"

enum {
    FP2_DSS_ADC_SAMPLES = 256,
    FP2_DSS_ADC_LOOPS = 72,
    FP2_DSS_CHIRPS_PER_LOOP = 3,
};

typedef struct {
    _Alignas(8) Fp2DssIq16 input[2][FP2_DSS_ADC_SAMPLES];
    _Alignas(8) Fp2DssIq16 spectrum[2][FP2_DSS_ADC_SAMPLES];
    _Alignas(8) Fp2DssIq16 twiddles[FP2_DSS_ADC_SAMPLES];
    _Alignas(8) int16_t window[FP2_DSS_ADC_SAMPLES / 2];
    uint16_t chirps_per_frame;
    uint16_t chirps_processed;
    uint8_t pending_writes;
    bool in_frame;
    bool ready;
} Fp2DssAdc;

typedef enum {
    FP2_DSS_ADC_PENDING,
    FP2_DSS_ADC_FRAME_READY,
    FP2_DSS_ADC_FAULT,
} Fp2DssAdcResult;

// Configure the normal FP2 profile with four receivers and three transmitters.
// Call while RF and DMA are idle. Place adc in DSP L2 SRAM and the cube in the
// allocated L3 arena. L3 is MAR-cached: this adapter owns cache maintenance
// around EDMA; callers must not read/reuse a slab until completion. Keep both
// buffers alive through capture.
bool fp2_dss_adc_init(Fp2DssAdc *adc, const Fp2DssRadarCube *cube);

// Poll the DSP's frame-start and chirp-available flags. The caller owns those
// events and supplies the DMA polling budget for each wait. FRAME_READY means
// that all writes are complete. Consume the cube before polling the next frame.
// A hardware fault invalidates the frame and requires resetting the data path.
Fp2DssAdcResult fp2_dss_adc_poll(Fp2DssAdc *adc, uint32_t poll_limit);

// Call after consuming a ready frame. If processing ran into the next frame,
// that frame is skipped as a whole and capture resumes at the following frame start.
void fp2_dss_adc_resume(Fp2DssAdc *adc);

#if defined(FP2_RADAR_CAPTURE) || defined(FP2_RADAR_BENCH)
// Publish a frozen bench snapshot to the MSS through coherent bus aliases.
void fp2_dss_adc_capture_writeback(void);
#endif

#endif
