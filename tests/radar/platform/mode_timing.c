#include "dss_bench.h"
#include <assert.h>
#include <stdio.h>
volatile uint32_t fp2_dss_bench[FP2_BENCH_WORDS];
static uint32_t clock_value;
uint32_t fp2_dss_bench_cycles(void) { return clock_value; }
int main(void) {
    assert(FP2_BENCH_WORDS == 40);
#ifdef FP2_RADAR_SLEEP_APP
    assert(FP2_RADAR_BENCH_EXPECTED_MAGIC == UINT32_C(0x42540901));
#else
    assert(FP2_RADAR_BENCH_EXPECTED_MAGIC == UINT32_C(0x42540801));
#endif
    fp2_dss_bench[FP2_BENCH_CHIRP_MAX] = 123;
    fp2_dss_bench[FP2_BENCH_WINDOW_MAX] = 456;
    fp2_dss_bench[FP2_BENCH_RANGE_FFT_MAX] = 789;
    for (unsigned kind = FP2_MODE_FALL; kind <= FP2_MODE_VITAL; ++kind) {
        fp2_dss_mode_begin(kind, 1000);
        assert(fp2_dss_bench[0] & 1u);
        if (kind == FP2_MODE_FALL) {
            assert(fp2_dss_bench[FP2_BENCH_WINDOW_MAX] == 456);
            assert(fp2_dss_bench[FP2_BENCH_RANGE_FFT_MAX] == 789);
        }
        assert(fp2_dss_bench[FP2_MODE_ATTEMPTS] == 0);
        clock_value = 800;
        fp2_dss_mode_finish(kind + 1, 0);
        assert(!(fp2_dss_bench[0] & 1u));
        assert(fp2_dss_bench[FP2_BENCH_TOTAL] == 800);
        assert(fp2_dss_bench[FP2_BENCH_FRAME] == kind + 1);
        assert(fp2_dss_bench[FP2_BENCH_CHIRP_MAX] == 123);
    }
    assert(fp2_dss_bench[FP2_MODE_CLOUD_MAX] == 800);
    assert(fp2_dss_bench[FP2_MODE_FINE_MAX] == 800);
    assert(fp2_dss_bench[FP2_MODE_VITAL_MAX] == 800);
    assert(fp2_dss_bench[FP2_MODE_CLOUD_FRAMES] == 1);
    assert(fp2_dss_bench[FP2_MODE_FINE_FRAMES] == 1);
    assert(fp2_dss_bench[FP2_BENCH_CHIRPS] == 1);
    fp2_dss_bench[0] = UINT32_MAX-1;
    fp2_dss_mode_begin(FP2_MODE_VITAL, 1000);
    fp2_dss_bench[FP2_MODE_ATTEMPTS] = 150;
    clock_value = 900;
    fp2_dss_mode_finish(99, UINT32_MAX-199); /* one TSCL wrap: 1100 */
    assert(fp2_dss_bench[0] == 0);
    assert(fp2_dss_bench[FP2_BENCH_TOTAL] == 1100);
    assert(fp2_dss_bench[FP2_MODE_LONGEST] == 1100);
    assert(fp2_dss_bench[FP2_MODE_LONGEST_FRAME] == 99);
    assert(fp2_dss_bench[FP2_MODE_OVERRUNS] == 1);
    fp2_dss_mode_begin(FP2_MODE_CLOUD, 1000);
    clock_value = 100;
    fp2_dss_mode_finish(100, 0);
    assert(fp2_dss_bench[FP2_MODE_ATTEMPTS] == 0);
    assert(fp2_dss_bench[FP2_MODE_OVERRUNS] == 1);
    assert(fp2_dss_bench[FP2_MODE_LONGEST] == 1100);
    fp2_dss_bench[FP2_MODE_FINE_FRAMES] = 0;
    fp2_dss_mode_begin(FP2_MODE_FALL, 1000);
    fp2_dss_bench[FP2_MODE_BUDGET_EXHAUSTED] = 1;
    fp2_dss_mode_finish(101, 0);
    assert(fp2_dss_bench[FP2_MODE_FINE_FRAMES] == 1);
    fp2_dss_mode_begin(FP2_MODE_FALL, 1000);
    fp2_dss_mode_finish(102, 0);
    assert(fp2_dss_bench[FP2_MODE_FINE_FRAMES] == 1);
    puts("mode timing: schema, reset, seqlock/wrap, per-class maxima and overrun pass");
    return 0;
}
