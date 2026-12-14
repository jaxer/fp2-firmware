#ifndef FP2_RADAR_MSS_BENCH_H
#define FP2_RADAR_MSS_BENCH_H

#ifdef FP2_RADAR_BENCH
#include "radar_bench.h"
#include <stdbool.h>
#ifndef FP2_RADAR_BENCH_DSS
#error "timing relay requires fp2_dss_bench's linked DSS address"
#endif
#if defined(FP2_RADAR_CAPTURE)
#error "stage timing relay currently is separate from capture"
#endif

static void fp2_mss_bench_say(Fp2MssSciA *uart, uint8_t id, uint32_t value) {
    const uint8_t payload[] = {0xf2, id, 2, (uint8_t)(value >> 24), (uint8_t)(value >> 16),
                               (uint8_t)(value >> 8), (uint8_t)value};
    uint8_t frame[FP2_WIRE_FRAME_OVERHEAD + sizeof(payload)];
    static uint8_t sequence;
    const size_t size = fp2_wire_encode(frame, sizeof(frame), sequence++, 5, payload, sizeof(payload));
    fp2_mss_scia_queue(uart, frame, size);
}

static inline bool fp2_mss_bench_snapshot(const volatile uint32_t *source,
                                          uint32_t snapshot[FP2_BENCH_WORDS]) {
    const uint32_t sequence = source[FP2_BENCH_SEQUENCE];
    if (sequence & 1u) return false;
    for (unsigned i = 0; i < FP2_BENCH_WORDS; ++i) snapshot[i] = source[i];
    return source[FP2_BENCH_SEQUENCE] == sequence &&
           snapshot[FP2_BENCH_MAGIC] == FP2_RADAR_BENCH_EXPECTED_MAGIC;
}

static inline bool fp2_mss_bench_room(const Fp2MssSciA *uart,unsigned frames) {
    const unsigned available=((unsigned)uart->tx_read-uart->tx_write-1u)&(FP2_SCIA_TX_BYTES-1u);
    return available>=frames*(FP2_WIRE_FRAME_OVERHEAD+7u);
}

static void fp2_mss_bench_report(Fp2MssSciA *uart, uint32_t now_ms, uint32_t processed) {
#ifdef FP2_RADAR_SLEEP_APP
    if (fp2_mss_sleep_control_quiet(now_ms)) return;
#endif
    static uint32_t reported_ms;
    if (now_ms - reported_ms < FP2_RADAR_BENCH_REPORT_MS) return;
    const volatile uint32_t *const source = (const volatile uint32_t *)(uintptr_t)
        (UINT32_C(0x57000000) + FP2_RADAR_BENCH_DSS);
    uint32_t snapshot[FP2_BENCH_WORDS];
    if (!fp2_mss_bench_room(uart,1+FP2_BENCH_WORDS) || !fp2_mss_bench_snapshot(source, snapshot)) return;
    reported_ms = now_ms;
    fp2_mss_bench_say(uart, 0x56, processed);
    for (unsigned i = 0; i < FP2_BENCH_WORDS; ++i) {
        fp2_mss_bench_say(uart, (uint8_t)(0x60 + i), snapshot[i]);
    }
}
#ifdef FP2_RADAR_SLEEP_APP
#include "mss_sleep_sensor.h"
#include "mss_sleep_dma.h"
#include "mss_sleep_completion.h"

static uint32_t fp2_mss_sleep_observation[11];
static inline void fp2_mss_sleep_bench_observe(uint32_t points, uint32_t tracks,
    uint32_t ever, uint32_t acquired, uint32_t locked, uint32_t gate,
    uint32_t history, float area_energy, uint32_t range) {
    uint32_t *p=fp2_mss_sleep_observation;
    p[0]+=points; p[1]+=points!=0; if (points>p[2]) p[2]=points;
    p[3]=tracks;p[4]=ever;p[5]=acquired;p[6]=locked;p[7]=gate;p[8]=history;
    union {float value;uint32_t bits;} value={.value=area_energy};
    p[9]=value.bits;p[10]=range;
}

static inline bool fp2_mss_sleep_observation_snapshot(uint32_t out[FP2_SLEEP_OBS_WORDS]) {
    const volatile uint32_t *core=(const volatile uint32_t *)(uintptr_t)
        (UINT32_C(0x57000000)+FP2_RADAR_BENCH_DSS);
    // The main frame seqlock is flushed odd before work, then even after all
    // observation cache lines reach L2. The tail alone could expose its even
    // counter while a different cache line was still being written back.
    const uint32_t frame_sequence=core[FP2_BENCH_SEQUENCE];
    if (frame_sequence&1) return false;
    const volatile uint32_t *p=core+FP2_BENCH_WORDS;
    const uint32_t sequence=p[FP2_SLEEP_OBS_SEQUENCE];
    if (sequence&1) return false;
    for (unsigned i=0;i<FP2_SLEEP_OBS_WORDS;++i) out[i]=p[i];
    return frame_sequence==core[FP2_BENCH_SEQUENCE] &&
        sequence==p[FP2_SLEEP_OBS_SEQUENCE] && out[FP2_SLEEP_OBS_MAGIC]==FP2_SLEEP_OBS_MAGIC_VALUE;
}

#include "mss_sleep_bench_stream.h"

static inline void fp2_mss_sleep_bench_path(Fp2MssSciA *uart,uint32_t now_ms,
                                           const Fp2MssSleepSensor *sensor) {
    (void)uart;
    static uint32_t previous_ms;
    static bool sent;
    if (!sensor->range_configured) return;
    if (!fp2_mss_sleep_path_ready) {
        if (!sent || now_ms-previous_ms>=60000) fp2_mss_sleep_path_requested=true;
        return;
    }

    fp2_mss_sleep_path_words[1]=now_ms;
    sent=true;previous_ms=now_ms;
    fp2_mss_sleep_path_ready=false;
    fp2_sleep_stream_capture_path(fp2_mss_sleep_path_words,
        (const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_EDMA_CC,
        (const volatile uint32_t *)(uintptr_t)UINT32_C(0x51048000));
}

extern uint32_t __stack_bottom[], __stack_top[];
#define FP2_SLEEP_STACK_PATTERN UINT32_C(0xa55ac33c)
static inline void fp2_mss_sleep_bench_stack_init(void) {
    uintptr_t stack;
    __asm__ volatile ("mov %0, sp" : "=r"(stack));
    // Leave the active frame and a small compiler spill allowance untouched.
    for (uint32_t *p=__stack_bottom;(uintptr_t)p+64<stack;++p) *p=FP2_SLEEP_STACK_PATTERN;
}

static inline void fp2_mss_sleep_bench_sensor(Fp2MssSciA *uart,uint32_t now_ms,
                                      const Fp2MssSleepSensor *sensor) {
    if (fp2_mss_sleep_control_quiet(now_ms)) return;
    static uint32_t reported_ms;
    if (now_ms-reported_ms<FP2_RADAR_BENCH_REPORT_MS) return;
    if (!fp2_mss_bench_room(uart,1+FP2_SLEEP_STATUS_END-FP2_SLEEP_STATUS_MAGIC)) return;
    uint32_t observation[FP2_SLEEP_OBS_WORDS]={0};
    const bool valid=sensor->range_configured && fp2_mss_sleep_observation_snapshot(observation);
    // Retry through one physical frame to avoid always sampling a busy DSP.
    // A dead/odd writer still cannot suppress independent startup diagnostics.
    if (!valid && now_ms-reported_ms<FP2_RADAR_BENCH_REPORT_MS+FP2_MSS_SLEEP_FRAME_MS) return;
    reported_ms=now_ms;
    // Repeated boot-local evidence survives a lost one-shot ACK log. Bits0..6
    // follow the seven preset attributes; the low byte is the last ACK's ID.
    fp2_mss_bench_say(uart,0x3a,(fp2_mss_sleep_control_acks&0xffffu)<<16 |
        fp2_mss_sleep_control_mask<<8 | fp2_mss_sleep_control_last);
    const uint32_t *lowest=__stack_bottom;
    while (lowest<__stack_top && *lowest==FP2_SLEEP_STACK_PATTERN) ++lowest;
    const volatile uint32_t *cc=(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_EDMA_CC;
    const Fp2MssSleepRfTrace *rf=&fp2_mss_sleep_rf_trace;
    const uint32_t words[]={UINT32_C(0x534c5035),sensor->step,sensor->rf.status,sensor->dpm.stage,
        (uint32_t)sensor->acquisition.phase | (sensor->acquisition.completion<<8),
        sensor->rf.command,sensor->rf.attempts,sensor->rf.retry_reason,
        (sensor->range_configured ? 1u : 0u)|(sensor->frame_outstanding ? 2u : 0u)|(sensor->run_requested ? 4u : 0u),
        now_ms-sensor->step_started_ms,
        sensor->range_configured ? *(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_HWA_REGISTERS : 0,
        *(const volatile uint32_t *)(uintptr_t)(FP2_MSS_SLEEP_ADC_REGISTERS+0x240),
        *(const volatile uint32_t *)(uintptr_t)FP2_MSS_SLEEP_VIM_RANGE_PENDING,
        sensor->range_configured ? cc[0x2068/4] : 0,
        sensor->range_configured ? cc[0x1020/4] : 0,
        sensor->range_configured ? cc[0x1050/4] : 0,
        sensor->range_configured ? cc[0x300/4] : 0,
        sensor->range_configured ? cc[0x318/4] : 0,
        (uint32_t)((uintptr_t)__stack_top-(uintptr_t)lowest),
        __stack_bottom[0]==FP2_SLEEP_STACK_PATTERN ? 1u : 0u,(uint32_t)sensor->dpm.status,
        rf->tx_message,rf->tx_subblock,rf->rx_result,
        rf->rx_message,rf->rx_subblock,rf->rx_status0,
        rf->rx_status1,rf->errors,rf->error.message,
        rf->error.subblock,rf->error.status0,rf->error.status1,
        rf->async_count,rf->initial_calibration,rf->runtime_calibration,
        rf->events[0].message,rf->events[0].subblock,rf->events[0].status0,
        rf->events[0].status1,rf->events[1].message,rf->events[1].subblock,
        rf->events[1].status0,rf->events[1].status1,rf->events[2].message,
        rf->events[2].subblock,rf->events[2].status0,rf->events[2].status1,
        rf->events[3].message,rf->events[3].subblock,rf->events[3].status0,
        rf->events[3].status1,
        fp2_mss_sleep_uart_rx_bytes,fp2_mss_sleep_uart_rx_errors,
        fp2_mss_sleep_uart_last_errors,uart->transmit_overflow ? 1u : 0u};
    _Static_assert(sizeof(words)/sizeof(words[0])==FP2_SLEEP_STATUS_OBS_VALID-FP2_SLEEP_STATUS_MAGIC,
                   "Sleep sensor telemetry layout");
    for (unsigned i=0;i<sizeof(words)/sizeof(words[0]);++i)
        fp2_mss_bench_say(uart,(uint8_t)(FP2_SLEEP_STATUS_MAGIC+i),words[i]);
    fp2_mss_bench_say(uart,FP2_SLEEP_STATUS_OBS_VALID,valid ? 1u : 0u);
    for (unsigned i=2;i<FP2_SLEEP_OBS_MSS_HEAD;++i)
        fp2_mss_bench_say(uart,(uint8_t)(FP2_SLEEP_STATUS_OBS_FRAME+i-2),valid ? observation[i] : 0);
    for (unsigned i=0;i<11;++i)
        fp2_mss_bench_say(uart,(uint8_t)(FP2_SLEEP_STATUS_MSS_INPUT_POINTS+i),fp2_mss_sleep_observation[i]);
    for (unsigned i=FP2_SLEEP_OBS_MSS_HEAD;i<FP2_SLEEP_OBS_WORDS;++i)
        fp2_mss_bench_say(uart,(uint8_t)(FP2_SLEEP_STATUS_OBS_MSS_HEAD+i-FP2_SLEEP_OBS_MSS_HEAD),valid ? observation[i] : 0);
    _Static_assert(FP2_SLEEP_STATUS_END<=256,"Sleep telemetry fits generic f2xx relay");
}
#endif
#endif
#endif
