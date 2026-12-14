#include "dss_adc.h"
#include "dss_bench.h"
#include "dss_range.h"
#ifdef FP2_RADAR_CAPTURE
#include "radar_capture_events.h"
#endif

// Maintenance contract: two ADC lanes overlap DMA with per-chirp window/FFT.
// A lane's prior spectrum write must drain before that storage is reused; both
// final writes must drain before FRAME_READY. FRAME_START is serviced before a
// simultaneous chirp, and chirps without a serviced start are deliberately
// discarded. Preserve these transitions and the writeback+invalidate+wait at
// frame completion: L3 is cached and unrelated dirty history must survive.
// Register accesses and the hot path stay direct: abstract dispatch in the chirp
// loop can lose TI scheduling/headroom. Host tests prove sequencing, not cache
// latency or the RF deadline; those need compiler reports and a device bench.

#define DSS_REG_BASE UINT32_C(0x02000400)
#define ADCBUF_BASE UINT32_C(0x21000000)
#define EDMA_ADC UINT32_C(0x02010000)
#define EDMA_CUBE UINT32_C(0x020a0000)
#define LOCAL_L2_FIRST UINT32_C(0x007e0000)
#define LOCAL_L2_END UINT32_C(0x00820000)
#define EDMA_L2_ALIAS UINT32_C(0x10000000)
#define L3_FIRST UINT32_C(0x20000000)
#define L3_END UINT32_C(0x200c0000)
#define DSP_EVENTS UINT32_C(0x01800000)
#define DSP_EVENT_CLEAR UINT32_C(0x01800040)
#define L1D_WRITEBACK_INVALIDATE UINT32_C(0x01845044)
#define CACHEABLE_L3 UINT32_C(0x01848080)       // MAR32: 0x20000000, the radar cube and clutter history.
#define CACHEABLE_HSRAM UINT32_C(0x01848084)    // MAR33: 0x21000000, the ADC buffer and HSRAM history.

enum {
    RX_CHANNELS = 4,
    ADC_BYTES = FP2_DSS_ADC_SAMPLES * sizeof(Fp2DssIq16),
    DMM_SWINT1 = 0x260,
    ADC_CFG1 = 0x33c,
    ADC_CFG2 = 0x340,
    ADC_CFG3 = 0x344,
    ADC_CFG4 = 0x348,
    DMA_QUEUE = 0x240,
    DMA_MISSED = 0x300,
    DMA_MISSED_CLEAR = 0x308,
    DMA_REGION_ACCESS = 0x340,
    DMA_EVENT_CLEAR = 0x2008,
    DMA_EVENT_SET = 0x2010,
    DMA_EVENT_DISABLE = 0x2028,
    DMA_SECONDARY_CLEAR = 0x2040,
    DMA_INTERRUPT_DISABLE = 0x2058,
    DMA_PENDING = 0x2068,
    DMA_INTERRUPT_CLEAR = 0x2070,
    DMA_PARAM = 0x4000,
    DMA_PARAM_BYTES = 32,
    DMA_SOURCE = 4,
    FRAME_START = 1 << 26,
    CHIRP_AVAILABLE = 1 << 27,
};

static const uint8_t adc_channels[] = {7, 10};
static const uint8_t cube_channels[] = {11, 12};

static inline volatile uint32_t *reg(uint32_t address) {
    return (volatile uint32_t *)(uintptr_t)address;
}

#if defined(FP2_RADAR_CAPTURE) || defined(FP2_RADAR_BENCH)
void fp2_dss_adc_capture_writeback(void) {
    *reg(L1D_WRITEBACK_INVALIDATE) = 1;
    while ((*reg(L1D_WRITEBACK_INVALIDATE) & 1) != 0) {
    }
}
#endif

static void configure_adc_buffer(void) {
    const uint32_t receiver_mask = UINT32_C(0xf) << 6;
    *reg(DSS_REG_BASE + DMM_SWINT1) &= ~(UINT32_C(1) << 17);
    uint32_t format = *reg(DSS_REG_BASE + ADC_CFG1);
    // DFE source, chirp mode, complex samples, separate receiver blocks.
    format &= ~(receiver_mask | (UINT32_C(1) << 13) | (UINT32_C(1) << 5) |
                (UINT32_C(1) << 2));
    format |= UINT32_C(1) << 12;
    *reg(DSS_REG_BASE + ADC_CFG1) = format;
    // Offsets are measured in units of 16 bytes.
    const uint32_t stride = ADC_BYTES / 16;
    const uint32_t offset_mask = UINT32_C(0x07ff07ff);
    *reg(DSS_REG_BASE + ADC_CFG2) = (*reg(DSS_REG_BASE + ADC_CFG2) & ~offset_mask) |
                                   (stride << 16);
    *reg(DSS_REG_BASE + ADC_CFG3) = (*reg(DSS_REG_BASE + ADC_CFG3) & ~offset_mask) |
                                   (3 * stride << 16) | (2 * stride);
    // Each bank raises chirp-available after one chirp. The fields store count minus one.
    *reg(DSS_REG_BASE + ADC_CFG4) &= ~(UINT32_C(0x3ff) << 16);
    *reg(DSS_REG_BASE + ADC_CFG1) = format | receiver_mask;
}

static void configure_transfer(uint32_t controller, unsigned channel, unsigned shadow,
                               unsigned queue, uint32_t source, uint32_t destination,
                               uint16_t bytes, uint16_t arrays, uint16_t source_stride,
                               uint16_t destination_stride, uint16_t frames,
                               uint16_t destination_frame_stride, bool ab_sync) {
    const uint32_t event = UINT32_C(1) << channel;
    *reg(controller + DMA_REGION_ACCESS) |= event;
    *reg(controller + DMA_EVENT_DISABLE) = event;
    *reg(controller + DMA_EVENT_CLEAR) = event;
    *reg(controller + DMA_SECONDARY_CLEAR) = event;
    *reg(controller + DMA_MISSED_CLEAR) = event;
    *reg(controller + DMA_INTERRUPT_DISABLE) = event;
    *reg(controller + DMA_INTERRUPT_CLEAR) = event;
    volatile uint32_t *queue_register = reg(controller + DMA_QUEUE + 4 * (channel / 8));
    const unsigned queue_shift = 4 * (channel % 8);
    *queue_register = (*queue_register & ~(UINT32_C(7) << queue_shift)) | (queue << queue_shift);
    const uint32_t shadow_offset = DMA_PARAM + DMA_PARAM_BYTES * shadow;
    const uint32_t words[] = {
        // Normal completion (TCCMODE=0); ITCINTEN/TCINTEN cover every trigger.
        (UINT32_C(3) << 20) | (channel << 12) | (ab_sync ? 4u : 0u),
        source,
        ((uint32_t)arrays << 16) | bytes,
        destination,
        ((uint32_t)destination_stride << 16) | source_stride,
        shadow_offset,  // BCNTRLD=0; unused for AB-sync, CCNT=1 for A-sync.
        (uint32_t)destination_frame_stride << 16,  // SRCCIDX=0.
        frames,
    };
    volatile uint32_t *reload = reg(controller + shadow_offset);
    volatile uint32_t *active = reg(controller + DMA_PARAM + DMA_PARAM_BYTES * channel);
    for (unsigned i = 0; i < sizeof(words) / sizeof(words[0]); ++i) {
        reload[i] = words[i];
        active[i] = words[i];
    }
}

bool fp2_dss_adc_init(Fp2DssAdc *adc, const Fp2DssRadarCube *cube) {
    const uintptr_t state = (uintptr_t)adc;
    if (state < LOCAL_L2_FIRST || state > LOCAL_L2_END - sizeof(*adc) ||
        (state & 7) != 0 || cube == NULL || cube->antenna_count != FP2_RADAR_ANTENNAS ||
        cube->range_count == 0 || cube->range_count > FP2_DSS_ADC_SAMPLES ||
        cube->loop_count != FP2_DSS_ADC_LOOPS || cube->layout > FP2_DSS_CUBE_RANGE_MAJOR) {
        return false;
    }
    const uintptr_t cube_base = (uintptr_t)cube->bins;
    const size_t samples = (size_t)cube->loop_count * cube->antenna_count * cube->range_count;
    if (cube->capacity < samples || (cube_base & 3) != 0 || cube_base < L3_FIRST ||
        cube_base > L3_END - samples * sizeof(Fp2DssIq16)) {
        return false;
    }

    adc->ready = false;
    if (fp2_dss_range_window_coefficients(FP2_DSS_ADC_SAMPLES, adc->window,
                                          FP2_DSS_ADC_SAMPLES / 2) != FP2_DSS_ADC_SAMPLES / 2 ||
        fp2_dss_range_twiddles(FP2_DSS_ADC_SAMPLES, adc->twiddles,
                               FP2_DSS_ADC_SAMPLES) != FP2_DSS_ADC_SAMPLES - 4) {
        return false;
    }
    const uint16_t row_bytes = cube->range_count * sizeof(Fp2DssIq16);
    adc->chirps_per_frame = cube->loop_count * FP2_DSS_CHIRPS_PER_LOOP;
    adc->chirps_processed = 0;
    adc->pending_writes = 0;
    adc->in_frame = false;
    configure_adc_buffer();
    for (unsigned lane = 0; lane < 2; ++lane) {
        const uint32_t input = (uint32_t)(uintptr_t)adc->input[lane] + EDMA_L2_ALIAS;
        const uint32_t output = (uint32_t)(uintptr_t)adc->spectrum[lane] + EDMA_L2_ALIAS;
        configure_transfer(EDMA_ADC, adc_channels[lane], 64 + lane, 0,
                           ADCBUF_BASE + lane * ADC_BYTES, input,
                           ADC_BYTES, RX_CHANNELS / 2, 2 * ADC_BYTES, 0, 1, 0, false);
        const uint16_t rows = adc->chirps_per_frame * RX_CHANNELS / 2;
        if (cube->layout == FP2_DSS_CUBE_RANGE_MAJOR) {
            // One event scatters a receiver spectrum across all range slabs.
            // Both B/C indices are signed 16-bit: 3456 and 8 bytes at 72 x 12.
            configure_transfer(EDMA_CUBE, cube_channels[lane], 66 + lane, 1,
                               output, (uint32_t)cube_base + lane * sizeof(Fp2DssIq16),
                               sizeof(Fp2DssIq16), cube->range_count, sizeof(Fp2DssIq16),
                               cube->loop_count * cube->antenna_count * sizeof(Fp2DssIq16),
                               rows, 2 * sizeof(Fp2DssIq16), true);
        } else {
            configure_transfer(EDMA_CUBE, cube_channels[lane], 66 + lane, 1,
                               output, (uint32_t)cube_base + lane * row_bytes,
                               row_bytes, rows, 0, 2 * row_bytes, 1, 0, false);
        }
    }
    // Frame processing reads the cube and its history thousands of times. Uncached,
    // those reads cost a third of the frame time.
    *reg(CACHEABLE_L3) = 1;
    *reg(CACHEABLE_HSRAM) = 1;
    *reg(DSP_EVENT_CLEAR) = FRAME_START | CHIRP_AVAILABLE;
    adc->ready = true;
    return true;
}

void fp2_dss_adc_resume(Fp2DssAdc *adc) {
    if (adc == NULL || !adc->ready || adc->in_frame) {
        return;
    }
    // Events of a frame that started during processing describe chirps already lost.
    *reg(DSP_EVENT_CLEAR) = FRAME_START | CHIRP_AVAILABLE;
}

static bool wait_transfer(uint32_t controller, unsigned channel, uint32_t poll_limit) {
    const uint32_t event = UINT32_C(1) << channel;
    while (poll_limit-- != 0) {
        if ((*reg(controller + DMA_MISSED) & event) != 0) {
            FP2_BENCH_FAULT(controller == EDMA_ADC ? 0x11 : 0x12);
            return false;
        }
        if ((*reg(controller + DMA_PENDING) & event) != 0) {
            *reg(controller + DMA_INTERRUPT_CLEAR) = event;
            return true;
        }
    }
    FP2_BENCH_FAULT(controller == EDMA_ADC ? 0x21 : 0x22);
    return false;
}

static bool drain_spectrum(Fp2DssAdc *adc, unsigned lane, uint32_t poll_limit) {
    const uint8_t pending = UINT8_C(1) << lane;
    if ((adc->pending_writes & pending) == 0) {
        return true;
    }
    if (!wait_transfer(EDMA_CUBE, cube_channels[lane], poll_limit)) {
        adc->ready = false;
        return false;
    }
    adc->pending_writes &= (uint8_t)~pending;
    return true;
}

static bool capture_chirp(Fp2DssAdc *adc, uint32_t poll_limit) {
    for (unsigned lane = 0; lane < 2; ++lane) {
        *reg(EDMA_ADC + DMA_PARAM + DMA_PARAM_BYTES * adc_channels[lane] + DMA_SOURCE) =
            ADCBUF_BASE + lane * ADC_BYTES;
    }
    *reg(EDMA_ADC + DMA_EVENT_SET) = UINT32_C(1) << adc_channels[0];
    for (unsigned receiver = 0; receiver < RX_CHANNELS; ++receiver) {
        const unsigned lane = receiver & 1;
        if (receiver + 1 < RX_CHANNELS) {
            *reg(EDMA_ADC + DMA_EVENT_SET) = UINT32_C(1) << adc_channels[lane ^ 1];
        }
#ifdef FP2_RADAR_BENCH_ADC
        FP2_BENCH_BEGIN(wait);
        bool copied = wait_transfer(EDMA_ADC, adc_channels[lane], poll_limit);
        FP2_BENCH_MAX(wait, FP2_BENCH_ADC_WAIT_MAX);
        FP2_BENCH_BEGIN(drain);
        bool drained = copied && drain_spectrum(adc, lane, poll_limit);
        FP2_BENCH_MAX(drain, FP2_BENCH_DRAIN_MAX);
        FP2_BENCH_BEGIN(window);
        bool windowed = drained && fp2_dss_window_range_chirp(adc->input[lane], FP2_DSS_ADC_SAMPLES,
                                                           FP2_DSS_ADC_SAMPLES, adc->window);
        FP2_BENCH_MAX(window, FP2_BENCH_WINDOW_MAX);
        FP2_BENCH_BEGIN(fft);
        bool transformed = windowed && fp2_dss_range_fft(adc->input[lane], FP2_DSS_ADC_SAMPLES,
                                                       adc->twiddles, adc->spectrum[lane]);
        FP2_BENCH_MAX(fft, FP2_BENCH_RANGE_FFT_MAX);
        if (!transformed) {
#else
        if (!wait_transfer(EDMA_ADC, adc_channels[lane], poll_limit) ||
            !drain_spectrum(adc, lane, poll_limit) ||
            !fp2_dss_window_range_chirp(adc->input[lane], FP2_DSS_ADC_SAMPLES,
                                         FP2_DSS_ADC_SAMPLES, adc->window) ||
            !fp2_dss_range_fft(adc->input[lane], FP2_DSS_ADC_SAMPLES, adc->twiddles,
                                adc->spectrum[lane])) {
#endif
            adc->ready = false;
            return false;
        }
        *reg(EDMA_CUBE + DMA_EVENT_SET) = UINT32_C(1) << cube_channels[lane];
        adc->pending_writes |= UINT8_C(1) << lane;
    }
    return true;
}

Fp2DssAdcResult fp2_dss_adc_poll(Fp2DssAdc *adc, uint32_t poll_limit) {
    if (adc == NULL || !adc->ready || poll_limit == 0) {
        return FP2_DSS_ADC_FAULT;
    }
    const uint32_t events = *reg(DSP_EVENTS) & (FRAME_START | CHIRP_AVAILABLE);
    if (events != 0) {
        *reg(DSP_EVENT_CLEAR) = events;
    }
    if ((events & FRAME_START) != 0) {
        FP2_BENCH_COUNT(FP2_BENCH_FRAME_STARTS);
        if (adc->in_frame) {
            FP2_BENCH_FAULT(0x31);
            adc->ready = false;
            return FP2_DSS_ADC_FAULT;
        }
#ifdef FP2_RADAR_CAPTURE
        fp2_dss_capture_frame_started();
#endif
        adc->in_frame = true;
    }
    if ((events & CHIRP_AVAILABLE) == 0) {
        return FP2_DSS_ADC_PENDING;
    }
    if (!adc->in_frame) {
        // A chirp of a frame whose start was discarded. Wait for the next frame start.
        return FP2_DSS_ADC_PENDING;
    }
    FP2_BENCH_COUNT(FP2_BENCH_CHIRPS);
#ifdef FP2_RADAR_BENCH_ADC
    FP2_BENCH_BEGIN(chirp);
#endif
    if (!capture_chirp(adc, poll_limit)) {
        FP2_BENCH_FAULT(0x33);
        adc->ready = false;
        return FP2_DSS_ADC_FAULT;
    }
#ifdef FP2_RADAR_BENCH_ADC
    FP2_BENCH_MAX(chirp, FP2_BENCH_CHIRP_MAX);
#endif
    if (++adc->chirps_processed < adc->chirps_per_frame) {
        return FP2_DSS_ADC_PENDING;
    }
    if (!drain_spectrum(adc, 0, poll_limit) || !drain_spectrum(adc, 1, poll_limit)) {
        return FP2_DSS_ADC_FAULT;
    }
    adc->chirps_processed = 0;
    adc->in_frame = false;
    // The DMA filled the cube behind the data cache. The cache also holds unwritten
    // history and state, so write it back while dropping the stale cube lines.
    *reg(L1D_WRITEBACK_INVALIDATE) = 1;
    while ((*reg(L1D_WRITEBACK_INVALIDATE) & 1) != 0) {
    }
    return FP2_DSS_ADC_FRAME_READY;
}
