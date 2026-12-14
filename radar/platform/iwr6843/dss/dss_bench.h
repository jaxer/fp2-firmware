#ifndef FP2_RADAR_DSS_BENCH_H
#define FP2_RADAR_DSS_BENCH_H

#if defined(FP2_RADAR_BENCH_ADC) && !defined(FP2_RADAR_BENCH)
#error "per-chirp timing also requires FP2_RADAR_BENCH"
#endif

#ifdef FP2_RADAR_BENCH
#include "radar_bench.h"
#if defined(FP2_BENCH_SLEEP_APP) && defined(FP2_RADAR_BENCH_ADC)
#error "sleep acquisition uses MSS HWA; DSS ADC timers apply to normal/fall only"
#endif
#if defined(FP2_RADAR_CAPTURE)
#error "stage timing currently is separate from capture"
#endif
extern volatile uint32_t fp2_dss_bench[];
#ifdef __TI_COMPILER_VERSION__
#include <c6x.h>
#define fp2_dss_bench_cycles() TSCL
#define FP2_BENCH_START_CLOCK() (TSCL = 0)
#elif defined(__TMS320C6X__)
static inline uint32_t fp2_dss_bench_cycles(void) {
    uint32_t value;
    __asm__ volatile ("mvc .S2 TSCL,%0" : "=b"(value));
    return value;
}
#define FP2_BENCH_START_CLOCK() __asm__ volatile ("mvc .S2 %0,TSCL" : : "b"(0))
#elif defined(FP2_RADAR_BENCH_TEST_CLOCK)
// Explicit host fixture, never interpreted as a device cycle measurement.
uint32_t fp2_dss_bench_cycles(void);
#define FP2_BENCH_START_CLOCK() ((void)0)
#else
#error "stage timing requires C6x or an explicit host test clock"
#endif

// Frame maxima are accumulated on DSS, rather than inferred from 1.103 s MSS
// snapshots. Unsigned subtraction tolerates one TSCL wrap per frame (<7.16 s).
static inline void fp2_dss_bench_publish(void) {
#if defined(__TMS320C6X__)
    volatile uint32_t *const wb = (volatile uint32_t *)(uintptr_t)UINT32_C(0x01845044);
    *wb = 1;
    while (*wb & 1u) {}
#endif
}
static inline void fp2_dss_mode_begin(uint32_t frame_class, uint32_t budget) {
    ++fp2_dss_bench[FP2_BENCH_SEQUENCE];
    for (unsigned i = frame_class == FP2_MODE_FALL ? 15 : 13; i <= 23; ++i) fp2_dss_bench[i] = 0;
    for (unsigned i = FP2_MODE_HITS; i <= FP2_MODE_BUDGET_EXHAUSTED; ++i) fp2_dss_bench[i] = 0;
    fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] = fp2_dss_bench[FP2_BENCH_STATIC_POINTS] = 0;
    if (frame_class == FP2_MODE_FALL) fp2_dss_bench[FP2_FALL_BENCH_INFER] = 0;
    fp2_dss_bench[FP2_MODE_FRAME_CLASS] = frame_class;
    fp2_dss_bench[FP2_MODE_BUDGET] = budget;
#if defined(__TMS320C6X__)
    const volatile uint32_t *const mar = (const volatile uint32_t *)(uintptr_t)UINT32_C(0x01848000);
    fp2_dss_bench[FP2_MODE_CACHE] = (mar[32] & 1u) | ((mar[33] & 1u) << 1) | ((mar[64] & 1u) << 2);
#endif
    fp2_dss_bench_publish();
}
static inline void fp2_dss_mode_finish(uint32_t frame, uint32_t started) {
    const uint32_t total = fp2_dss_bench_cycles() - started;
    const uint32_t kind = fp2_dss_bench[FP2_MODE_FRAME_CLASS];
    fp2_dss_bench[FP2_BENCH_TOTAL] = total;
    fp2_dss_bench[FP2_BENCH_FRAME] = frame;
    if (total > fp2_dss_bench[FP2_MODE_LONGEST]) {
        fp2_dss_bench[FP2_MODE_LONGEST] = total;
        fp2_dss_bench[FP2_MODE_LONGEST_FRAME] = frame;
    }
    if (kind == FP2_MODE_FALL && fp2_dss_bench[FP2_MODE_BUDGET_EXHAUSTED])
        ++fp2_dss_bench[FP2_MODE_FINE_FRAMES]; // fall: lifetime exhausted-frame count
    if (total > fp2_dss_bench[FP2_MODE_BUDGET]) ++fp2_dss_bench[FP2_MODE_OVERRUNS];
    if (kind >= FP2_MODE_CLOUD && kind <= FP2_MODE_VITAL) {
        const unsigned slot = FP2_MODE_CLOUD_MAX + kind - FP2_MODE_CLOUD;
        if (total > fp2_dss_bench[slot]) fp2_dss_bench[slot] = total;
        ++fp2_dss_bench[kind == FP2_MODE_VITAL ? FP2_BENCH_CHIRPS :
                        kind == FP2_MODE_FINE ? FP2_MODE_FINE_FRAMES : FP2_MODE_CLOUD_FRAMES];
    }
    fp2_dss_bench_publish();
    ++fp2_dss_bench[FP2_BENCH_SEQUENCE];
    fp2_dss_bench_publish();
}

#define FP2_BENCH_BEGIN(name) const uint32_t bench_started_##name = fp2_dss_bench_cycles()
#define FP2_BENCH_END(name, slot) (fp2_dss_bench[slot] += fp2_dss_bench_cycles() - bench_started_##name)
#define FP2_BENCH_COUNT(slot) (++fp2_dss_bench[slot])
#define FP2_BENCH_MAX(name, slot) do { \
    const uint32_t spent = fp2_dss_bench_cycles() - bench_started_##name; \
    if (spent > fp2_dss_bench[slot]) fp2_dss_bench[slot] = spent; \
} while (0)
#define FP2_BENCH_FAULT(code) (fp2_dss_bench[FP2_BENCH_FAULT] = (code))
#else
#define FP2_BENCH_BEGIN(name)
#define FP2_BENCH_END(name, slot) ((void)0)
#define FP2_BENCH_COUNT(slot) ((void)0)
#define FP2_BENCH_MAX(name, slot) ((void)0)
#define FP2_BENCH_FAULT(code) ((void)0)
#endif

#endif
