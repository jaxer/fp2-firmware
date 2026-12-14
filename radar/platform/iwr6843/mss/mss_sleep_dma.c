#include "mss_sleep_dma.h"

#include <stdbool.h>

enum {
    EDMA_QUEUE_ASSIGNMENT = 0x240 / 4,
    EDMA_MISSED_EVENT_CLEAR = 0x308 / 4,
    EDMA_REGION_ACCESS = 0x340 / 4,
    EDMA_EVENT_SET = 0x2010 / 4,
    EDMA_EVENT_ENABLE_CLEAR = 0x2028 / 4,
    EDMA_EVENT_ENABLE_SET = 0x2030 / 4,
    EDMA_SECONDARY_EVENT_CLEAR = 0x2040 / 4,
    EDMA_INTERRUPT_ENABLE_CLEAR = 0x2058 / 4,
    EDMA_INTERRUPT_ENABLE_SET = 0x2060 / 4,
    EDMA_INTERRUPT_PENDING_CLEAR = 0x2070 / 4,
    EDMA_PARAMETER_RAM = 0x4000,
    EDMA_PARAMETER_WORDS = 8,
    EDMA_PARAMETER_LINK = 5,
    EDMA_AB_SYNCHRONIZED = 1u << 2,
    EDMA_COMPLETION_SHIFT = 12,
    EDMA_COMPLETION_INTERRUPT = 1u << 20,
    EDMA_CHAIN_FINAL = 1u << 22,
    EDMA_CHAIN_INTERMEDIATE = 1u << 23,
    EDMA_HW_TRIGGER = 0x06080804,
    EDMA_INPUT_SIGNATURE = 7,
    EDMA_INPUT_SIGNATURE_SHADOW = 65,
    EDMA_OUTPUT_SIGNATURE = FP2_MSS_SLEEP_EDMA_OUTPUT_COMPLETION,
    EDMA_OUTPUT_SIGNATURE_SHADOW = 78,
    EDMA_FINE_TRIGGER = 33,
    EDMA_FINE_COPY = 34,
    EDMA_FINE_TRIGGER_FIRST = 79,
    EDMA_FINE_TRIGGER_COUNT = 3,
    EDMA_FINE_COPY_SHADOW = 82,
    EDMA_FINE_COPY_CHIRPS = 6,
    HWA_CONTROL = 0,
    HWA_TRIGGER = 0x04 / 4,
    HWA_RAM_SELECT = 0x18 / 4,
    HWA_FFT_THRESHOLD = 0x1c / 4,
    HWA_DITHER_SEED = 0x28 / 4,
    HWA_LOOP_COUNT_SHIFT = 8,
    HWA_START_PARAMETER_SHIFT = 20,
    HWA_STOP_PARAMETER_SHIFT = 24,
    HWA_FFT_ENABLE = 7,
    HWA_FFT_DITHER_ENABLE = 1u << 16,
    HWA_FIRST_PARAMETER = 0,
    HWA_LAST_PARAMETER = 3,
    HWA_PING_TRIGGER_MASK = 1u << HWA_FIRST_PARAMETER,
    HWA_PONG_TRIGGER_MASK = 1u << (HWA_FIRST_PARAMETER + 2),
    HWA_DONE_VIM_BIT = 1u << (FP2_MSS_SLEEP_HWA_DONE_INTERRUPT % 32),
};

const uint32_t fp2_mss_sleep_dma_signatures[4] = {1, 2, 4, 8};
uint32_t fp2_mss_sleep_dma_fine_trigger_words[2];

static void write_parameter(volatile uint32_t *words, const Fp2MssSleepRangeTransfer *transfer,
                            uint32_t option, uint16_t b_reload) {
    words[0] = option;
    words[1] = transfer->source;
    words[2] = ((uint32_t)transfer->b_count << 16) | transfer->a_count;
    words[3] = transfer->destination;
    words[4] = ((uint32_t)(uint16_t)transfer->destination_b_index << 16) |
               (uint16_t)transfer->source_b_index;
    words[5] = ((uint32_t)b_reload << 16) | 0xffffu;
    words[6] = ((uint32_t)(uint16_t)transfer->destination_c_index << 16) |
               (uint16_t)transfer->source_c_index;
    words[7] = transfer->c_count;
}

static volatile uint32_t *parameter(volatile uint32_t *cc, unsigned number) {
    return cc + EDMA_PARAMETER_RAM / 4 + number * EDMA_PARAMETER_WORDS;
}

uint32_t fp2_mss_sleep_stride_seen, fp2_mss_sleep_stride_repairs, fp2_mss_sleep_stride_faults;

bool fp2_mss_sleep_prepare_output_edma(volatile uint32_t *cc) {
    const uint32_t row=sizeof(Fp2MssSleepRangeCube)/FP2_MSS_SLEEP_RANGE_BINS;
    const uint32_t element=FP2_MSS_SLEEP_RX_CHANNELS*sizeof(Fp2MssSleepAcquisitionSample);
    const uint32_t expected=(row<<16)|element;
    bool valid=true;
    // Validate the ADC producer too: a recorded DSTBIDX=128 instead of 384
    // overlapped four 384-byte RX copies into 768 bytes. HWA RX2/3 then read
    // untouched SRAM. Both the live descriptor and its reload must agree.
    const uint32_t rx=FP2_MSS_SLEEP_ADC_SAMPLES*sizeof(Fp2MssSleepAcquisitionSample);
    const uint32_t input=(rx<<16)|rx;
    for (unsigned copy=0;copy<2;++copy) {
        volatile uint32_t *const words=parameter(cc,copy ? 64 : 9);
        if (words[4]!=input) {
            fp2_mss_sleep_stride_seen=words[4];
            words[4]=input;
            ++fp2_mss_sleep_stride_repairs;
        }
        if (words[4]!=input) valid=false;
    }
    for (unsigned bank=0;bank<2;++bank) for (unsigned copy=0;copy<2;++copy) {
        volatile uint32_t *const words=parameter(cc,copy ? 66+bank : 17+bank);
        const uint32_t before=words[4];
        if (before!=expected) {
            fp2_mss_sleep_stride_seen=before;
            words[4]=expected;
            ++fp2_mss_sleep_stride_repairs;
        }
        // Read back through the same peripheral port, before HWA is enabled.
        if (words[4]!=expected) valid=false;
    }
    if (!valid) ++fp2_mss_sleep_stride_faults;
    return valid;
}

static void link_parameter(volatile uint32_t *words, unsigned next) {
    const uint32_t offset = EDMA_PARAMETER_RAM + next * 32u;
    words[EDMA_PARAMETER_LINK] = (words[EDMA_PARAMETER_LINK] & 0xffff0000u) | offset;
}

static void prepare_channel(volatile uint32_t *cc, unsigned channel, uint32_t option) {
    const unsigned channel_bank = channel / 32;
    const uint32_t event = 1u << (channel % 32);
    const unsigned tcc = (option >> EDMA_COMPLETION_SHIFT) & 0x3fu;
    const unsigned queue_word = EDMA_QUEUE_ASSIGNMENT + channel / 8;
    const unsigned queue_shift = (channel % 8) * 4;
    cc[EDMA_REGION_ACCESS + channel_bank] |= event;
    cc[queue_word] &= ~(7u << queue_shift);
    cc[EDMA_EVENT_ENABLE_CLEAR + channel_bank] = event;
    cc[EDMA_SECONDARY_EVENT_CLEAR + channel_bank] = event;
    cc[EDMA_MISSED_EVENT_CLEAR + channel_bank] = event;
    cc[EDMA_INTERRUPT_PENDING_CLEAR + tcc / 32] = 1u << (tcc % 32);
}

static void update_completion(volatile uint32_t *cc, uint32_t option) {
    const unsigned tcc = (option >> EDMA_COMPLETION_SHIFT) & 0x3fu;
    const unsigned interrupt_enable = (option & EDMA_COMPLETION_INTERRUPT) ?
                                          EDMA_INTERRUPT_ENABLE_SET : EDMA_INTERRUPT_ENABLE_CLEAR;
    cc[interrupt_enable + tcc / 32] = 1u << (tcc % 32);
}

static void program_channel(volatile uint32_t *cc, const Fp2MssSleepRangeTransfer *transfer,
                            uint32_t option, uint16_t b_reload, bool event_driven) {
    const unsigned channel = transfer->channel;
    volatile uint32_t *active = parameter(cc, channel);
    volatile uint32_t *shadow = parameter(cc, transfer->shadow_parameter);
    prepare_channel(cc, channel, option);
    write_parameter(active, transfer, option, b_reload);
    update_completion(cc, option);
    if (event_driven) {
        const unsigned bank = channel / 32;
        const uint32_t event = 1u << (channel % 32);
        cc[EDMA_SECONDARY_EVENT_CLEAR + bank] = event;
        cc[EDMA_MISSED_EVENT_CLEAR + bank] = event;
        cc[EDMA_EVENT_ENABLE_SET + bank] = event;
    }

    write_parameter(shadow, transfer, option, b_reload);
    update_completion(cc, option);
    link_parameter(active, transfer->shadow_parameter);
    link_parameter(shadow, transfer->shadow_parameter);
}

static void program_signature(volatile uint32_t *cc, uint32_t source,
                              unsigned channel, unsigned shadow_parameter, uint32_t option) {
    const Fp2MssSleepRangeTransfer transfer = {
        .source = source,
        .destination = EDMA_HW_TRIGGER,
        .a_count = sizeof(uint32_t),
        .b_count = 2,
        .c_count = 1,
        .source_b_index = 2 * sizeof(uint32_t),
        .shadow_parameter = shadow_parameter,
        .channel = channel,
    };
    program_channel(cc, &transfer, option, transfer.b_count, false);
}

static void configure_range_edma(volatile uint32_t *cc, uint32_t cube, uint32_t signatures,
                                 uint32_t output_signature_option) {
    Fp2MssSleepRangeTransfers transfers;
    fp2_mss_sleep_range_transfers(&transfers, FP2_MSS_SLEEP_EDMA_ADC_BUFFER,
                                  FP2_MSS_SLEEP_EDMA_HWA_MEMORY, cube);
    const uint32_t chain = EDMA_AB_SYNCHRONIZED | EDMA_CHAIN_FINAL | EDMA_CHAIN_INTERMEDIATE;
    const uint32_t output = chain | (EDMA_OUTPUT_SIGNATURE << EDMA_COMPLETION_SHIFT);
    program_channel(cc, &transfers.adc, chain | (EDMA_INPUT_SIGNATURE << EDMA_COMPLETION_SHIFT), 0, true);
    program_signature(cc, signatures + sizeof(uint32_t), EDMA_INPUT_SIGNATURE, EDMA_INPUT_SIGNATURE_SHADOW, 0);
    program_channel(cc, &transfers.output[0], output, 0, true);
    program_channel(cc, &transfers.output[1], output | EDMA_COMPLETION_INTERRUPT, 0, true);
    program_signature(cc, signatures, EDMA_OUTPUT_SIGNATURE, EDMA_OUTPUT_SIGNATURE_SHADOW,
                      output_signature_option);
}

void fp2_mss_sleep_configure_range_edma(volatile uint32_t *cc, uint32_t cube, uint32_t signatures) {
    configure_range_edma(cc, cube, signatures, 0);
}

// Alternative fine-history producer chained entirely in EDMA (channels 33/34).
// The product copies the slice in fp2_mss_sleep_store_fine_range instead.
void fp2_mss_sleep_configure_fine_range_edma(volatile uint32_t *cc, uint32_t cube,
                                            uint32_t signatures, uint32_t trigger_words) {
    const uint32_t chain = EDMA_CHAIN_FINAL | EDMA_CHAIN_INTERMEDIATE;
    configure_range_edma(cc, cube, signatures, chain | (EDMA_FINE_TRIGGER << EDMA_COMPLETION_SHIFT));

    // Prime the trigger channel with a zero-length transfer. Its linked
    // sequence counts output chirps and chains exactly once on chirp six.
    prepare_channel(cc, EDMA_FINE_TRIGGER, 0);
    volatile uint32_t *const trigger = parameter(cc, EDMA_FINE_TRIGGER);
    for (unsigned word = 0; word < EDMA_PARAMETER_WORDS; ++word) {
        trigger[word] = word == 2 ? 1 : 0;
    }
    update_completion(cc, 0);
    static const uint16_t chirps[] = {
        EDMA_FINE_COPY_CHIRPS - 1, 1, FP2_MSS_SLEEP_CHIRPS_PER_FRAME - EDMA_FINE_COPY_CHIRPS,
    };
    for (unsigned i = 0; i < EDMA_FINE_TRIGGER_COUNT; ++i) {
        const Fp2MssSleepRangeTransfer counter = {
            .source = trigger_words,
            .destination = trigger_words + sizeof(uint32_t),
            .a_count = sizeof(uint32_t),
            .b_count = 1,
            .c_count = chirps[i],
        };
        uint32_t option = EDMA_AB_SYNCHRONIZED;
        if (i == 1) {
            option |= chain | (EDMA_FINE_COPY << EDMA_COMPLETION_SHIFT);
        }
        write_parameter(parameter(cc, EDMA_FINE_TRIGGER_FIRST + i), &counter, option, 1);
        update_completion(cc, option);
    }
    link_parameter(trigger, EDMA_FINE_TRIGGER_FIRST);
    for (unsigned i = 0; i < EDMA_FINE_TRIGGER_COUNT; ++i) {
        const unsigned next = (i + 1) % EDMA_FINE_TRIGGER_COUNT;
        link_parameter(parameter(cc, EDMA_FINE_TRIGGER_FIRST + i), EDMA_FINE_TRIGGER_FIRST + next);
    }
    cc[EDMA_EVENT_SET + EDMA_FINE_TRIGGER / 32] = 1u << (EDMA_FINE_TRIGGER % 32);

    const unsigned row_bytes = sizeof(Fp2MssSleepRangeCube) / FP2_MSS_SLEEP_RANGE_BINS;
    const unsigned slice_bytes = EDMA_FINE_COPY_CHIRPS * FP2_MSS_SLEEP_RX_CHANNELS *
                                 sizeof(Fp2MssSleepAcquisitionSample);
    const Fp2MssSleepRangeTransfer copy = {
        .source = cube,
        .destination = cube + sizeof(Fp2MssSleepRangeCube),
        .a_count = slice_bytes,
        .b_count = FP2_MSS_SLEEP_RANGE_BINS,
        .c_count = FP2_MSS_SLEEP_CHIRPS_PER_FRAME / EDMA_FINE_COPY_CHIRPS,
        .source_b_index = row_bytes,
        .destination_b_index = row_bytes,
        .destination_c_index = slice_bytes,
        .shadow_parameter = EDMA_FINE_COPY_SHADOW,
        .channel = EDMA_FINE_COPY,
    };
    program_channel(cc, &copy, EDMA_AB_SYNCHRONIZED, 0, false);
}

void fp2_mss_sleep_store_fine_range(volatile uint32_t *cube, unsigned frame, unsigned range) {
    enum { ROW_WORDS = sizeof(Fp2MssSleepRangeCube) / FP2_MSS_SLEEP_RANGE_BINS / sizeof(uint32_t),
           SLICE_WORDS = EDMA_FINE_COPY_CHIRPS * FP2_MSS_SLEEP_RX_CHANNELS,
           SLOTS = FP2_MSS_SLEEP_CHIRPS_PER_FRAME / EDMA_FINE_COPY_CHIRPS,
           BANK_WORDS = sizeof(Fp2MssSleepRangeCube) / sizeof(uint32_t) };
    const unsigned slot = frame % SLOTS;
    // The same 128 AB-synchronized 96-byte arrays that EDMA channel 34 would
    // move, copied after the source samples are complete.
    volatile uint32_t *const destination = cube + BANK_WORDS + range * ROW_WORDS + slot * SLICE_WORDS;
    const volatile uint32_t *const source = cube + range * ROW_WORDS;
    for (unsigned word = 0; word < SLICE_WORDS; ++word) destination[word] = source[word];
#ifdef FP2_RADAR_BENCH
    if (range+1==FP2_MSS_SLEEP_RANGE_BINS) ++fp2_mss_sleep_fine_history_copies;
#endif
}

void fp2_mss_sleep_store_fine_history(volatile uint32_t *cube, unsigned frame) {
    for (unsigned range=0;range<FP2_MSS_SLEEP_RANGE_BINS;++range)
        fp2_mss_sleep_store_fine_range(cube,frame,range);
}

void fp2_mss_sleep_arm_range_hwa(volatile uint32_t *hwa, volatile uint32_t *vim_mask_set) {
    const uint32_t loops = FP2_MSS_SLEEP_CHIRPS_PER_FRAME / 2;
    hwa[HWA_CONTROL] = (hwa[HWA_CONTROL] & ~(0xfffu << HWA_LOOP_COUNT_SHIFT)) | (loops << HWA_LOOP_COUNT_SHIFT);
    hwa[HWA_CONTROL] &= ~(0xfu << HWA_START_PARAMETER_SHIFT);
    hwa[HWA_CONTROL] = (hwa[HWA_CONTROL] & ~(0xfu << HWA_STOP_PARAMETER_SHIFT)) |
                       (HWA_LAST_PARAMETER << HWA_STOP_PARAMETER_SHIFT);
    hwa[HWA_CONTROL] &= ~(1u << 28);
    hwa[HWA_FFT_THRESHOLD] |= 0xffffffu;
    hwa[HWA_RAM_SELECT] |= HWA_FFT_DITHER_ENABLE;
    hwa[HWA_DITHER_SEED] = (hwa[HWA_DITHER_SEED] & 0xe0000000u) | 0x01234567u;
    hwa[HWA_DITHER_SEED] |= 1u << 31;
    hwa[HWA_DITHER_SEED] &= ~(1u << 31);

    *vim_mask_set = HWA_DONE_VIM_BIT;
    hwa[HWA_CONTROL] |= HWA_FFT_ENABLE;
    hwa[HWA_TRIGGER] = (hwa[HWA_TRIGGER] & 0xffff0000u) | HWA_PING_TRIGGER_MASK;
    hwa[HWA_TRIGGER] = (hwa[HWA_TRIGGER] & 0xffff0000u) | HWA_PONG_TRIGGER_MASK;
}

void fp2_mss_sleep_disarm_range_hwa(volatile uint32_t *hwa, volatile uint32_t *vim_mask_clear) {
    *vim_mask_clear = HWA_DONE_VIM_BIT;
    hwa[HWA_CONTROL] &= ~HWA_FFT_ENABLE;
}

#ifdef FP2_RADAR_BENCH
#include "radar_bench.h"
uint32_t fp2_mss_sleep_fine_history_copies;
uint32_t fp2_mss_sleep_path_words[44];
uint32_t fp2_mss_sleep_acquisition_words[FP2_SLEEP_STREAM_PATH_EXTRA_WORDS];

// A frozen per-RX prefix plus a hash of the whole96-sample input identifies
// stale lanes without filling missing samples or retaining another raw cube.
static void latch_receiver(uint32_t out[11],const volatile uint32_t *source) {
    uint32_t hash=UINT32_C(2166136261),nonzero=0,changes=0,previous=0;
    for (unsigned i=0;i<FP2_MSS_SLEEP_ADC_SAMPLES;++i) {
        const uint32_t value=source[i];
        if (i<8) out[i]=value;
        hash=(hash^value)*UINT32_C(16777619);
        nonzero+=value!=0;changes+=i!=0 && value!=previous;previous=value;
    }
    out[8]=hash;out[9]=nonzero;out[10]=changes;
}
bool fp2_mss_sleep_path_requested, fp2_mss_sleep_path_ready;

void fp2_mss_sleep_latch_path(void) {
    static uint32_t completed;
    ++completed;
    if (!fp2_mss_sleep_path_requested) return;
    fp2_mss_sleep_path_requested=false;
    const volatile uint32_t *adc=(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_ADC_REGISTERS;
    const volatile uint32_t *iq=(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_ADC_BUFFER;
    const volatile uint32_t *hwa=(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_HWA_MEMORY;
    const volatile uint32_t *l3=(const volatile uint32_t *)(uintptr_t)UINT32_C(0x51000000);
    const volatile uint32_t *cc=(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_EDMA_CC;
    // Both completion flags are set and HWA is disarmed by the caller. These
    // taps describe that boundary, not one atomic chirp; never clear events.
    const volatile uint32_t *fft=(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_HWA_PARAMETERS+8;
    const volatile uint32_t *output=cc+(0x4000+17*32)/4;
    const uint32_t words[]={UINT32_C(0x53504433),0,adc[0x260/4],adc[0x33c/4],
        adc[0x340/4],adc[0x344/4],adc[0x348/4],iq[0],iq[1],iq[2],iq[3],
        cc[(0x4000+9*32+4)/4],cc[(0x4000+9*32+12)/4],
        cc[(0x4000+17*32+4)/4],cc[(0x4000+17*32+12)/4],
        hwa[0],hwa[1],hwa[0x8000/4],hwa[0x8000/4+1],l3[0],fp2_mss_sleep_adc_before_open[0],fp2_mss_sleep_adc_before_open[1],
        hwa[(0x8000+19*16)/4],l3[(19*2304+16)/4],
        fft[0],fft[1],fft[2],fft[3],fft[4],fft[5],fft[6],fft[7],
        output[0],output[1],output[2],output[3],output[4],output[5],output[6],output[7]};
    for (unsigned i=0;i<40;++i) fp2_mss_sleep_path_words[i]=words[i];
    fp2_mss_sleep_path_words[40]=completed;
    fp2_mss_sleep_path_words[41]=fp2_mss_sleep_stride_seen;
    fp2_mss_sleep_path_words[42]=fp2_mss_sleep_stride_repairs;
    fp2_mss_sleep_path_words[43]=fp2_mss_sleep_stride_faults;
    uint32_t *extra=fp2_mss_sleep_acquisition_words;
    for (unsigned i=0;i<8;++i) {
        extra[i]=cc[(0x4000+9*32)/4+i];
        extra[8+i]=cc[(0x4000+64*32)/4+i];
        extra[16+i]=fft[16+i]; //parameter3, pong FFT.
    }
    for (unsigned rx=0;rx<4;++rx) {
        // Both HWA/output completion flags are latched; HWA is disarmed.
        // These are actual peripheral reads at that boundary, once/minute.
        const unsigned offset=(adc[(0x340/4)+rx/2]>>(16*(rx%2)))&0x7ffu;
        if (offset*16+FP2_MSS_SLEEP_ADC_SAMPLES*4<=0x8000u)
            latch_receiver(extra+24+11*rx,iq+offset*4);
        else for (unsigned i=0;i<11;++i) extra[24+11*rx+i]=UINT32_MAX;
        latch_receiver(extra+68+11*rx,hwa+96*rx);
        latch_receiver(extra+112+11*rx,hwa+0x4000/4+96*rx);
    }
    static const unsigned bins[3]={0,19,32};
    for (unsigned bin=0;bin<3;++bin) for (unsigned bank=0;bank<2;++bank)
        for (unsigned rx=0;rx<4;++rx)
            {
                extra[156+bin*8+bank*4+rx]=hwa[(0x8000+0x4000*bank)/4+bins[bin]*4+rx];
                extra[180+bin*8+bank*4+rx]=l3[bins[bin]*576+(142+bank)*4+rx];
            }
    fp2_mss_sleep_path_ready=true;
}
#endif
