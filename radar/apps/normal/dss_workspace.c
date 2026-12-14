#include "dss_workspace.h"

#if defined(__TI_COMPILER_VERSION__)
#include <c6x.h>
#endif

enum {
    PLANE_SAMPLES = FP2_DSS_NORMAL_RANGES * FP2_RADAR_ANTENNAS,
    CUBE_SAMPLES = FP2_DSS_ADC_LOOPS * PLANE_SAMPLES,
    L3_HISTORY_PLANES = 5,
    HSRAM_HISTORY_PLANES = FP2_DSS_CLUTTER_FRAMES - L3_HISTORY_PLANES,
    L3_HISTORY_RANGES = L3_HISTORY_PLANES * PLANE_SAMPLES /
                        (FP2_RADAR_ANTENNAS * FP2_DSS_CLUTTER_FRAMES),
    HSRAM_HISTORY_SAMPLES = (FP2_DSS_NORMAL_RANGES - L3_HISTORY_RANGES) *
                            FP2_RADAR_ANTENNAS * FP2_DSS_CLUTTER_FRAMES,
};

_Static_assert(sizeof(Fp2DssClutterHistory) == 10 * sizeof(void *), "history metadata uses existing padding");
_Static_assert(HSRAM_HISTORY_SAMPLES * sizeof(Fp2DssIq16) <= 0x8000, "history fits HSRAM");

// Keep the cube at the start of L3 for EDMA. Each history plane can move
// independently of the cube. Neither region contributes bytes to the image.
static struct {
    Fp2DssIq16 cube[CUBE_SAMPLES];
    Fp2DssIq16 history[L3_HISTORY_PLANES * PLANE_SAMPLES];
} l3 __attribute__((aligned(64), section(".dss_l3")));

static Fp2DssIq16 hsram_history[HSRAM_HISTORY_SAMPLES]
    __attribute__((aligned(64), section(".dss_hsram")));

static Fp2DssFrameScratch scratch __attribute__((aligned(32)));

bool fp2_dss_normal_workspace_init(Fp2DssWorkspace *workspace) {
    if (!workspace) {
        return false;
    }
    workspace->cube = (Fp2DssRadarCube){
        .bins = l3.cube,
        .capacity = CUBE_SAMPLES,
        .range_count = FP2_DSS_NORMAL_RANGES,
        .loop_count = FP2_DSS_ADC_LOOPS,
        .antenna_count = FP2_RADAR_ANTENNAS,
        .layout = FP2_DSS_CUBE_RANGE_MAJOR,
    };
    workspace->scratch = &scratch;
    Fp2DssIq16 *planes[FP2_DSS_CLUTTER_FRAMES];
    for (size_t i = 0; i < L3_HISTORY_PLANES; ++i) {
        planes[i] = l3.history + i * PLANE_SAMPLES;
    }
    for (size_t i = 0; i < HSRAM_HISTORY_PLANES; ++i) {
        planes[L3_HISTORY_PLANES + i] = hsram_history + i * PLANE_SAMPLES;
    }
    const bool initialized = fp2_dss_clutter_init(&workspace->history, &workspace->cube, planes, PLANE_SAMPLES);
    // Reuse the cleared allocations as [range][antenna][frame]. The split is
    // 132 ranges in L3 and 80 in HSRAM; every range occupies six complete lines.
    for (size_t i = HSRAM_HISTORY_PLANES * PLANE_SAMPLES; i < HSRAM_HISTORY_SAMPLES; ++i) {
#if defined(__TI_COMPILER_VERSION__)
        _mem4(hsram_history + i) = 0;
#else
        hsram_history[i] = (Fp2DssIq16){0};
#endif
    }
    workspace->history.planes[1] = hsram_history;
    workspace->history.layout = FP2_DSS_HISTORY_RANGE_BANKS;
    workspace->history.split_range = L3_HISTORY_RANGES;
    return initialized;
}
