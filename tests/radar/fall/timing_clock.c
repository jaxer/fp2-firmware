#include "dss_bench.h"
volatile uint32_t fp2_dss_bench[FP2_BENCH_WORDS];
uint32_t fp2_dss_bench_cycles(void) { static uint32_t clock; return ++clock; }
