#include "radar_antenna.h"
#include "dss_frame.h"
#include "dss_bench.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

volatile uint32_t fp2_dss_bench[FP2_BENCH_WORDS];
uint32_t fp2_dss_bench_cycles(void) {
    static uint32_t clock = UINT32_MAX - 1000;
    return clock += 11;
}
bool product_fp2_dss_process_frame(Fp2DssWorkspace *, const Fp2RadarAntennaConfig *,
                                   Fp2DssClutterMode, uint32_t, uint32_t, Fp2RadarFrameDescriptor *);
static uint32_t seed = 6843;
static uint32_t word(void) { return seed = seed * UINT32_C(1664525) + UINT32_C(1013904223); }

int main(void) {
    static Fp2DssFrameScratch scratch[2];
    static Fp2DssIq16 cube[212 * 72 * 12], history[2][212 * 12 * 8];
    Fp2RadarAntennaConfig antenna = {.geometry = fp2_radar_normal_geometry};
    fp2_radar_load_phase_record(NULL, 0, &antenna.calibration);
    for (unsigned test = 0; test < 2000; ++test) {
        for (size_t i = 0; i < sizeof(cube) / sizeof(*cube); ++i) {
            uint32_t value = word();
            if (test % 7 == 0) value = 0;
            if (test % 7 == 1) value &= UINT32_C(0x003f003f);
            if (test % 7 == 2) value = value & 1 ? UINT32_C(0x7fff8000) : UINT32_C(0x80007fff);
            memcpy(cube+i,&value,4);
        }
        for (size_t i = 0; i < sizeof(history[0]) / sizeof(history[0][0]); ++i) {
            const uint32_t value = word();memcpy(&history[0][i],&value,4);
        }
        memcpy(history[1],history[0],sizeof(history[0]));
        for (size_t i = 0; i < sizeof(scratch[0].conditioned) / sizeof(Fp2DssIq16); ++i) {
            const uint32_t value = word();memcpy(scratch[0].conditioned+i,&value,4);
        }
        memcpy(scratch[1].conditioned,scratch[0].conditioned,sizeof(scratch[0].conditioned));
        Fp2DssWorkspace workspace[2];
        for (unsigned i = 0; i < 2; ++i) workspace[i] = (Fp2DssWorkspace){
            .cube = {cube,212*72*12,212,72,12,FP2_DSS_CUBE_RANGE_MAJOR},
            .history = {.planes = {history[i],history[i]+132*12*8},.plane_samples = 212*12,
                        .oldest = test%8,.layout = FP2_DSS_HISTORY_RANGE_BANKS,.split_range = 132},
            .scratch = &scratch[i],
        };
        for (unsigned i = 0; i < FP2_BENCH_WORDS; ++i) fp2_dss_bench[i] = 0;
        Fp2RadarFrameDescriptor a,b;
        const Fp2DssClutterMode mode = (Fp2DssClutterMode)(test%5);
        const uint32_t frame = test%13;
        assert(product_fp2_dss_process_frame(workspace,&antenna,mode,frame,0x7e1000,&a));
        assert(fp2_dss_process_frame(workspace+1,&antenna,mode,frame,0x7e1000,&b));
        assert(!memcmp(&a,&b,sizeof(a)));
        assert(!memcmp(&scratch[0].points,&scratch[1].points,sizeof(scratch[0].points)));
        assert(!memcmp(history[0],history[1],sizeof(history[0])));
        assert(!memcmp(scratch[0].conditioned,scratch[1].conditioned,sizeof(scratch[0].conditioned)));
        assert(workspace[0].history.oldest == workspace[1].history.oldest);
        assert(fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] == b.dynamic_count);
        assert(fp2_dss_bench[FP2_BENCH_STATIC_POINTS] == b.static_count);
        assert(fp2_dss_bench[FP2_BENCH_EXTRA_ATTEMPTS] <= 4);
        assert(fp2_dss_bench[FP2_BENCH_EXTRA_POINTS] <= 1);
        assert(fp2_dss_bench[FP2_BENCH_CONDITION] && fp2_dss_bench[FP2_BENCH_SPECTRUM]);
    }
    puts("Bench on/off: 2000 full-frame differential cases, five modes, zero point/message/history/retained-buffer mismatches");
    return 0;
}
