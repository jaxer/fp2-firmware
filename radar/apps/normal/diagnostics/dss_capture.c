#include "mailbox_port.h"
#include "dss_capture.h"
#include "dss_angle.h"

#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#endif

#if defined(__TI_COMPILER_VERSION__) || defined(__TMS320C6X__) || defined(FP2_DSS_CAPTURE_TEST_CLOCK)
#define CAPTURE_CLOCK 1
typedef struct { uint32_t previous, milliseconds, remainder, frame_start, maximum_gap; bool started; } CaptureClock;
#ifdef __TI_COMPILER_VERSION__
#pragma DATA_SECTION(clock_state, ".dss_l3")
#endif
static CaptureClock clock_state;

#ifdef __TI_COMPILER_VERSION__
#pragma FUNC_ALWAYS_INLINE(cycles)
#endif
static uint32_t cycles(void) {
#if defined(FP2_DSS_CAPTURE_TEST_CLOCK)
    extern uint32_t fp2_dss_capture_test_cycles(void);
    return fp2_dss_capture_test_cycles();
#elif defined(__TI_COMPILER_VERSION__)
    return TSCL;
#else
    uint32_t value;
    __asm__ volatile ("mvc .S2 TSCL,%0" : "=b"(value));
    return value;
#endif
}
#endif

void fp2_dss_capture_clock_start(void) {
#ifdef CAPTURE_CLOCK
#if defined(__TI_COMPILER_VERSION__)
    TSCL = 0;
#elif defined(__TMS320C6X__) && !defined(FP2_DSS_CAPTURE_TEST_CLOCK)
    __asm__ volatile ("mvc .S2 %0,TSCL" : : "b"(0));
#endif
    clock_state.milliseconds=clock_state.remainder=clock_state.frame_start=clock_state.maximum_gap=0;
    clock_state.started=false;
    clock_state.previous = cycles();
#endif
}

#ifdef __TI_COMPILER_VERSION__
#pragma FUNC_CANNOT_INLINE(fp2_dss_capture_clock_poll)
#endif
void fp2_dss_capture_clock_poll(void) {
#ifdef CAPTURE_CLOCK
    const uint32_t now = cycles();
    const uint32_t delta = now - clock_state.previous;
    clock_state.previous = now;
    // Poll even while held: TSCL wraps every 7.16 s at 600 MHz. Split the
    // quotient and remainder so delta + remainder cannot overflow.
    // A normal poll spans <100 ms. Subtraction avoids pulling a division
    // sequence into this size-constrained bench image (even 6 s is 6000 turns).
    uint32_t remainder=delta;
    while(remainder>=600000u) {remainder-=600000u;++clock_state.milliseconds;}
    clock_state.remainder += remainder;
    if (clock_state.remainder >= 600000u) {
        clock_state.remainder -= 600000u;
        ++clock_state.milliseconds;
    }
#endif
}

void fp2_dss_capture_frame_started(void) {
#ifdef CAPTURE_CLOCK
    fp2_dss_capture_clock_poll();
    const uint32_t gap = clock_state.milliseconds - clock_state.frame_start;
    if (clock_state.started && gap > clock_state.maximum_gap) clock_state.maximum_gap = gap;
    clock_state.frame_start = clock_state.milliseconds;
    clock_state.started = true;
#endif
}

#if FP2_DSS_STATIC_ELEVATION_GROUPS != FP2_DSS_WEAK_STATIC || \
    FP2_DSS_STATIC_COHERENT_CHIRPS != (FP2_DSS_WEAK_STATIC ? 8 : 1) || \
    FP2_DSS_STATIC_PROPOSAL_FILTER != FP2_DSS_WEAK_STATIC
#error Capture flags require the complete weak-static preset or its complete ablation
#endif

#ifndef FP2_RADAR_CAPTURE_IDLE_FRAME
#define FP2_RADAR_CAPTURE_IDLE_FRAME 100
#endif
#ifndef FP2_RADAR_CAPTURE_DYNAMIC_MIN
#define FP2_RADAR_CAPTURE_DYNAMIC_MIN 3
#endif
#ifndef FP2_RADAR_CAPTURE_QUIET_FRAMES
#define FP2_RADAR_CAPTURE_QUIET_FRAMES 300
#endif
_Static_assert(FP2_RADAR_CAPTURE_QUIET_FRAMES > 0, "capture quiet interval must be positive");
_Static_assert(sizeof(((Fp2DssFrameScratch *)0)->heatmap) >= FP2_CAPTURE_SNAPSHOT_BYTES,
               "capture snapshot fits the dead heatmap");
_Static_assert(sizeof(Fp2RadarAntennaGeometry) == 24 && sizeof(Fp2RadarPhaseCalibration) == 100,
               "capture stores the active calibration without struct padding");
_Static_assert(offsetof(Fp2DssAdc, spectrum) == sizeof(((Fp2DssAdc *)0)->input),
               "ADC scratch is consecutive");
_Static_assert(FP2_CAPTURE_CONDITIONED_BYTES <= sizeof(((Fp2DssAdc *)0)->input) +
               sizeof(((Fp2DssAdc *)0)->spectrum), "mode-zero snapshot stays inside dead ADC buffers");

static struct {
    Fp2RadarCaptureRequest request;
    uint32_t quiet;
    bool held, sent;
} capture;

#if FP2_RADAR_CAPTURE_RAW || defined(CAPTURE_CLOCK)
static void copy_bytes(void *destination, const void *source, size_t count) {
    uint8_t *to = destination;
    const uint8_t *from = source;
    for (size_t i = 0; i < count; ++i) {
        to[i] = from[i];
    }
}

#endif

#if FP2_RADAR_CAPTURE_RAW
void fp2_dss_capture_before(Fp2DssWorkspace *workspace) {
    // input[2] plus spectrum[0] are dead after the last DMA has drained.
    copy_bytes(&workspace->scratch->adc, workspace->scratch->conditioned,
                FP2_CAPTURE_CONDITIONED_BYTES);
}
#endif

#ifdef __TI_COMPILER_VERSION__
#pragma FUNC_ALWAYS_INLINE(trigger)
#endif
static uint32_t trigger(const Fp2RadarFrameDescriptor *frame) {
#if !FP2_RADAR_CAPTURE_RAW
    return FP2_RADAR_CAPTURE_IDLE_FRAME && frame->frame_number==FP2_RADAR_CAPTURE_IDLE_FRAME ? FP2_CAPTURE_IDLE : 0;
#else
#if FP2_RADAR_CAPTURE_DYNAMIC_MIN > 0
    const bool quiet = capture.quiet >= FP2_RADAR_CAPTURE_QUIET_FRAMES;
    if (frame->dynamic_count < FP2_RADAR_CAPTURE_DYNAMIC_MIN) {
        if (!quiet) {
            ++capture.quiet;
        }
    } else {
        capture.quiet = 0;
    }
#endif
    if (FP2_RADAR_CAPTURE_IDLE_FRAME && frame->frame_number == FP2_RADAR_CAPTURE_IDLE_FRAME) {
        return FP2_CAPTURE_IDLE;
    }
#if FP2_RADAR_CAPTURE_DYNAMIC_MIN > 0
    if (frame->dynamic_count < FP2_RADAR_CAPTURE_DYNAMIC_MIN) {
        return 0;
    }
    // A proposal needs fresh quiet processed frames. The MSS owns spacing and
    // storage budgets for raw and compact records; unseen frames never qualify.
    if (quiet) {
        return FP2_CAPTURE_ACTIVITY;
    }
#endif
    return 0;
#endif
}

void fp2_dss_capture_after(Fp2DssWorkspace *workspace, const Fp2RadarAntennaConfig *antenna,
                          Fp2DssClutterMode mode, const Fp2RadarFrameDescriptor *frame) {
    const uint32_t reason = trigger(frame);

#if FP2_RADAR_CAPTURE_RAW
    const Fp2DssClutterHistory *history = &workspace->history;
    if (history->layout != FP2_DSS_HISTORY_RANGE_BANKS || history->split_range > FP2_DSS_NORMAL_RANGES ||
        !history->planes[0] || !history->planes[1]) {
        return;
    }
#endif
    uint8_t *const snapshot = (uint8_t *)workspace->scratch->heatmap;
    Fp2RadarCaptureHeader *const header = (Fp2RadarCaptureHeader *)snapshot;
    for (size_t i = 0; i < sizeof(*header); ++i) {
        snapshot[i] = 0;
    }
    header->magic = FP2_CAPTURE_MAGIC;
#if FP2_RADAR_CAPTURE_RAW
    header->version = FP2_CAPTURE_VERSION;
    header->header_bytes = sizeof(*header);
#endif
    header->record_bytes = sizeof(*header);
#if FP2_RADAR_CAPTURE_RAW
    header->record_bytes = FP2_CAPTURE_RECORD_BYTES;
    header->flags |= FP2_CAPTURE_BLOCKING_RAW;
#endif
    header->frame_number = frame->frame_number;
    header->reason = reason;
    // Replay the actual captured TI image on the host. These function entries
    // are a capture-only ABI; no ELF or matching build directory is required.
#if defined(__TI_COMPILER_VERSION__) && FP2_RADAR_CAPTURE_RAW
    const uint32_t replay[] = {UINT32_C(0x31524954),
        (uint32_t)(uintptr_t)fp2_dss_normal_workspace_init,
        (uint32_t)(uintptr_t)fp2_dss_process_frame,
        (uint32_t)(uintptr_t)fp2_dss_capture_after,
        offsetof(Fp2DssFrameScratch, conditioned)};
    copy_bytes(header->reserved + 20, replay, sizeof(replay));
#endif
#if FP2_RADAR_CAPTURE_RAW
    header->cube_bytes = FP2_CAPTURE_CUBE_BYTES;
    header->history_bytes = FP2_CAPTURE_HISTORY_BYTES;
    header->conditioned_bytes = FP2_CAPTURE_CONDITIONED_BYTES;
    header->points_bytes = FP2_CAPTURE_POINTS_BYTES;
    header->ranges = FP2_DSS_NORMAL_RANGES;
    header->loops = FP2_DSS_ADC_LOOPS;
    header->antennas = FP2_RADAR_ANTENNAS;
    header->history_frames = FP2_DSS_CLUTTER_FRAMES;
    header->oldest = history->oldest;
    header->mode = mode;
#else
    (void)mode; (void)antenna;
#endif
#if FP2_RADAR_CAPTURE_RAW
    header->dynamic_count = frame->dynamic_count;
    header->static_count = frame->static_count;
#if FP2_DSS_CAPON_LAGS && (defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C6X__))
    header->flags |= 2;  // Lag-folded Capon; absent in recordings predating it.
#endif
    header->flags |= 4;  // Ratio SNR and 0.03 fine loading.
#if FP2_DSS_WEAK_STATIC
    header->flags |= 8;  // Complete bounded-static product preset.
#endif
    header->waveform = 1;  // Fixed normal profile validated by dss_control.c.
#endif
#if FP2_RADAR_CAPTURE_RAW
    copy_bytes(header->geometry, &antenna->geometry, sizeof(header->geometry));
    copy_bytes(header->calibration, &antenna->calibration, sizeof(header->calibration));
    fp2_radar_encode_frame(header->message, frame);
    uint8_t *to = snapshot + sizeof(*header);
    const size_t first = history->split_range * FP2_RADAR_ANTENNAS * FP2_DSS_CLUTTER_FRAMES *
                          sizeof(Fp2DssIq16);
    copy_bytes(to, history->planes[0], first);
    copy_bytes(to + first, history->planes[1], FP2_CAPTURE_HISTORY_BYTES - first);
    to += FP2_CAPTURE_HISTORY_BYTES;
    copy_bytes(to, &workspace->scratch->adc, FP2_CAPTURE_CONDITIONED_BYTES);
    to += FP2_CAPTURE_CONDITIONED_BYTES;
    copy_bytes(to, workspace->scratch->points.slots[frame->frame_number & 1], FP2_CAPTURE_POINTS_BYTES);
#endif
#ifdef CAPTURE_CLOCK
    fp2_dss_capture_clock_poll();
    const uint32_t timing[] = {FP2_CAPTURE_TIMING_MAGIC, clock_state.maximum_gap,
        clock_state.milliseconds - clock_state.frame_start, 0};
    if (clock_state.started) copy_bytes(header->reserved + 40, timing, sizeof(timing));
#endif
    capture.request = (Fp2RadarCaptureRequest){FP2_CAPTURE_MAGIC,
        (uint32_t)(uintptr_t)snapshot, frame->frame_number, (uint32_t)(uintptr_t)workspace->cube.bins};
    capture.held = true;
    capture.sent = false;
}

bool fp2_dss_capture_held(void) {
    return capture.held;
}

void fp2_dss_capture_publish(Fp2RadarMailbox *mailbox) {
    if (capture.held && !capture.sent &&
        fp2_radar_mailbox_send(mailbox, FP2_CAPTURE_CHANNEL,
                               (const uint8_t *)&capture.request, sizeof(capture.request))) {
        capture.sent = true;
    }
}

bool fp2_dss_capture_ack(const Fp2RadarCaptureAck *ack) {
    if (!capture.held || ack->magic != FP2_CAPTURE_ACK ||
        ack->frame_number != capture.request.frame_number ||
        ack->status < FP2_CAPTURE_MORE || ack->status > FP2_CAPTURE_FAILED) {
        return false;
    }
    capture.held = false;
    return true;
}
