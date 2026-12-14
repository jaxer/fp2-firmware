#include "dss_fall_frame.h"

#include "dss_fall_doppler.h"
#include "dss_fall_motion.h"
#include "dss_fall_points.h"
#include "dss_fall_score.h"
#include "dss_fall_static.h"

#include "dss_bench.h"

#ifdef FP2_RADAR_BENCH
static bool timed_fp2_dss_fall_build_input(const Fp2DssRadarCube *cube,
                               const Fp2DssFallDopplerCoefficients *coefficients,
                               Fp2DssFallDopplerScratch *scratch, int16_t *gathered,
                               size_t gathered_capacity, float tensor[FP2_DSS_FALL_INPUT_FLOATS]) {
    FP2_BENCH_BEGIN(stage);
    const bool result = fp2_dss_fall_build_input(cube, coefficients, scratch, gathered, gathered_capacity, tensor);
    FP2_BENCH_END(stage, FP2_FALL_BENCH_INPUT);
    return result;
}
static void timed_fp2_dss_fall_infer(Fp2DssFallNetworkWorkspace *workspace, const Fp2DssFallModel *model,
                        float input[FP2_DSS_FALL_INPUT_FLOATS], float output[2]) {
    FP2_BENCH_BEGIN(stage);
    fp2_dss_fall_infer(workspace, model, input, output);
    FP2_BENCH_END(stage, FP2_FALL_BENCH_INFER);
}
static bool timed_fp2_dss_fall_motion_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssIq16 *conditioned, size_t capacity) {
    FP2_BENCH_BEGIN(stage);
    const bool result = fp2_dss_fall_motion_prepare(cube, conditioned, capacity);
    FP2_BENCH_END(stage, FP2_FALL_BENCH_MOTION);
    return result;
}
static bool timed_fp2_dss_fall_static_prepare(const Fp2DssRadarCube *cube,
                                 Fp2DssFallStaticHistory *history,
                                 Fp2DssIq16 *conditioned, size_t capacity) {
    FP2_BENCH_BEGIN(stage);
    const bool result = fp2_dss_fall_static_prepare(cube, history, conditioned, capacity);
    FP2_BENCH_END(stage, FP2_FALL_BENCH_STATIC);
    return result;
}
static float timed_fp2_dss_fall_score_push(Fp2DssFallScore *state, const float output[2]) {
    FP2_BENCH_BEGIN(stage);
    const float result = fp2_dss_fall_score_push(state, output);
    FP2_BENCH_END(stage, FP2_FALL_BENCH_SCORE);
    return result;
}
static size_t timed_fp2_dss_fall_points_bounded(const Fp2DssIq16 *conditioned,
                            const Fp2DssFallDopplerCoefficients *coefficients,
                            const Fp2DssFallDetectionGrid *grid, const Fp2DssFallSteeringTables *steering,
                            Fp2DssFallPointScratch *scratch, Fp2RadarPoint *points, size_t capacity,
                            size_t *remaining) {
    FP2_BENCH_BEGIN(stage);
    const size_t result = fp2_dss_fall_points_bounded(conditioned, coefficients, grid, steering, scratch, points, capacity, remaining);
    FP2_BENCH_END(stage, FP2_FALL_BENCH_POINTS);
    return result;
}
#define fp2_dss_fall_build_input timed_fp2_dss_fall_build_input
#define fp2_dss_fall_infer timed_fp2_dss_fall_infer
#define fp2_dss_fall_motion_prepare timed_fp2_dss_fall_motion_prepare
#define fp2_dss_fall_static_prepare timed_fp2_dss_fall_static_prepare
#define fp2_dss_fall_score_push timed_fp2_dss_fall_score_push
#define fp2_dss_fall_points_bounded timed_fp2_dss_fall_points_bounded
#endif

enum {
    CUBE_SAMPLES = FP2_DSS_FALL_RANGES * FP2_DSS_ADC_LOOPS * FP2_RADAR_ANTENNAS,
    LAST_FRAME_WITHOUT_MOTION = 33,
};

typedef struct {
    Fp2DssFallModel model;
    Fp2DssFallScore score;
    Fp2DssIq16 cube[CUBE_SAMPLES] __attribute__((aligned(8)));
    Fp2DssIq16 conditioned[FP2_DSS_FALL_STATIC_SAMPLES];
    Fp2DssFallStaticHistory clutter;
    Fp2DssFallDetectionGrid grid;
    Fp2DssFallSteeringTables steering;
} Fp2DssFallL3;

_Static_assert(offsetof(Fp2DssFallL3, score) == 26968, "mode 8 score history address");
_Static_assert(offsetof(Fp2DssFallL3, cube) == 27368, "mode 8 L3 capture follows the history");

// The mode 8 boot image owns L3. Keep the model at the address written by MSS.
#ifdef __TMS320C6X__
__attribute__((section(".dss_l3")))
#endif
static Fp2DssFallL3 fall_l3 __attribute__((aligned(32)));

static struct {
    Fp2DssAdc adc;
    Fp2DssFallDopplerCoefficients coefficients;
    Fp2DssFallPointScratch points __attribute__((aligned(8)));
    int16_t gathered[2 * FP2_DSS_ADC_LOOPS];
    float input[FP2_DSS_FALL_INPUT_FLOATS];
    Fp2DssFallNetworkWorkspace network;
    Fp2DssFallPresence presence;
    bool antenna_ready;
} fall_scratch __attribute__((aligned(32)));

bool fp2_dss_fall_frame_init(Fp2DssFallFrame *frame) {
    if (frame == NULL || !fp2_dss_fall_doppler_init(&fall_scratch.coefficients)) {
        return false;
    }
    for (size_t age = 0; age < FP2_DSS_FALL_SCORE_FRAMES; ++age) {
        fall_l3.score.output[age][0] = 0.0f;
        fall_l3.score.output[age][1] = 0.0f;
    }
    Fp2DssFallPresence *presence = &fall_scratch.presence;
    for (size_t age = 0; age < FP2_DSS_FALL_PRESENCE_FRAMES; ++age) {
        for (size_t range = 0; range < FP2_RADAR_FALL_PRESENCE_BINS; ++range) {
            presence->history[age][range] = 0.0f;
        }
    }
    for (size_t range = 0; range < FP2_RADAR_FALL_PRESENCE_BINS; ++range) {
        presence->bins[range] = 0.0f;
    }
    presence->level = 0.0f;
    presence->frames = 0;
    presence->ready = false;
    fall_scratch.antenna_ready = false;
    fp2_dss_fall_static_reset(&fall_l3.clutter);
    frame->cube = (Fp2DssRadarCube){
        .bins = fall_l3.cube,
        .capacity = CUBE_SAMPLES,
        .range_count = FP2_DSS_FALL_RANGES,
        .loop_count = FP2_DSS_ADC_LOOPS,
        .antenna_count = FP2_RADAR_ANTENNAS,
    };
    frame->adc = &fall_scratch.adc;
    frame->model = &fall_l3.model;
    return true;
}

static bool frame_is_bound(const Fp2DssFallFrame *frame) {
    return frame != NULL && frame->model == &fall_l3.model && frame->cube.bins == fall_l3.cube &&
           frame->cube.range_count == FP2_DSS_FALL_RANGES && frame->cube.loop_count == FP2_DSS_ADC_LOOPS &&
           frame->cube.antenna_count == FP2_RADAR_ANTENNAS && frame->cube.capacity == CUBE_SAMPLES;
}

bool fp2_dss_fall_frame_score(const Fp2DssFallFrame *frame, float *score) {
    if (score == NULL || !frame_is_bound(frame) ||
        !fp2_dss_fall_build_input(&frame->cube, &fall_scratch.coefficients,
                                   &fall_scratch.points.doppler, fall_scratch.gathered,
                                   2 * FP2_DSS_ADC_LOOPS, fall_scratch.input)) {
        return false;
    }
    float output[2];
    fp2_dss_fall_infer(&fall_scratch.network, frame->model, fall_scratch.input, output);
    *score = fp2_dss_fall_score_push(&fall_l3.score, output);
    return true;
}

static bool prepare_static(const Fp2DssFallFrame *frame, uint32_t frame_number) {
    return fp2_dss_fall_static_prepare(&frame->cube, &fall_l3.clutter, fall_l3.conditioned,
                                      FP2_DSS_FALL_STATIC_SAMPLES) &&
           (frame_number <= LAST_FRAME_WITHOUT_MOTION ||
            fp2_dss_fall_detect(fall_l3.conditioned, &fall_scratch.coefficients, &fall_l3.grid,
                                &fall_scratch.points.doppler, &fall_scratch.presence));
}

static void report_presence(Fp2RadarFallFrameMessage *message) {
    const Fp2DssFallPresence *presence = &fall_scratch.presence;
    for (size_t range = 0; range < FP2_RADAR_FALL_PRESENCE_BINS; ++range) {
        message->presence_bins[range] = presence->bins[range];
    }
    message->presence_level = presence->level;
    message->presence_bin_count = FP2_RADAR_FALL_PRESENCE_BINS;
    message->process_presence = presence->ready;
}

bool fp2_dss_fall_frame_measure(const Fp2DssFallFrame *frame, Fp2RadarFallFrameMessage *message) {
    if (message == NULL || !frame_is_bound(frame) || !prepare_static(frame, message->cloud.frame_number) ||
        !fp2_dss_fall_frame_score(frame, &message->fall_score)) {
        return false;
    }
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] = message->cloud.dynamic_count;
    fp2_dss_bench[FP2_BENCH_STATIC_POINTS] = message->cloud.static_count;
#endif
    report_presence(message);
    return true;
}

void fp2_dss_fall_frame_set_antenna(const Fp2RadarAntennaConfig *antenna) {
    fp2_dss_fall_steering(antenna, &fall_l3.steering);
    fall_scratch.antenna_ready = true;
}

bool fp2_dss_fall_frame_process(const Fp2DssFallFrame *frame, Fp2DssPointBanks *banks,
                                 uint32_t point_address, uint32_t frame_number,
                                 Fp2RadarFallFrameMessage *message) {
    const Fp2RadarFrameDescriptor bank_span = {
        .dss_address = point_address,
        .dynamic_count = 2 * FP2_DSS_FRAME_POINTS,
    };
    Fp2RadarPointSpan mapped;
    if (banks == NULL || message == NULL || !frame_is_bound(frame) || !fall_scratch.antenna_ready ||
        !fp2_radar_point_span(&bank_span, &mapped) ||
        !fp2_dss_fall_motion_prepare(&frame->cube, fall_l3.conditioned, FP2_DSS_FALL_STATIC_SAMPLES) ||
        !fp2_dss_fall_detect(fall_l3.conditioned, &fall_scratch.coefficients, &fall_l3.grid,
                             &fall_scratch.points.doppler, NULL)) {
        return false;
    }

    const unsigned slot = frame_number & 1;
    Fp2RadarPoint *points = banks->slots[slot];
    for (size_t i = 0; i < FP2_DSS_FRAME_POINTS; ++i) {
        points[i] = (Fp2RadarPoint){0};
    }
    // One refinement budget for both views, so a clutter/invalid-projection
    // storm cannot monopolize acquisition's single cube.
    size_t remaining = FP2_DSS_FALL_REFINEMENT_CAP ? FP2_DSS_FALL_REFINEMENT_CAP : SIZE_MAX;
    const size_t dynamic = fp2_dss_fall_points_bounded(fall_l3.conditioned, &fall_scratch.coefficients, &fall_l3.grid,
                                              &fall_l3.steering, &fall_scratch.points, points,
                                              FP2_DSS_FRAME_POINTS, &remaining);
    if (!prepare_static(frame, frame_number)) {
        return false;
    }
    size_t stationary = 0;
    if (frame_number > LAST_FRAME_WITHOUT_MOTION) {
        stationary = fp2_dss_fall_points_bounded(fall_l3.conditioned, &fall_scratch.coefficients, &fall_l3.grid,
                                         &fall_l3.steering, &fall_scratch.points, points + dynamic,
                                         FP2_DSS_FRAME_POINTS - dynamic, &remaining);
    }
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_MODE_BUDGET_EXHAUSTED] = remaining == 0;
#endif
    if (!fp2_dss_fall_frame_score(frame, &message->fall_score)) {
        return false;
    }
    message->cloud = (Fp2RadarFrameDescriptor){
        .dss_address = point_address + slot * sizeof(banks->slots[0]),
        .dynamic_count = (uint32_t)dynamic,
        .static_count = (uint32_t)stationary,
        .frame_number = frame_number,
    };
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] = message->cloud.dynamic_count;
    fp2_dss_bench[FP2_BENCH_STATIC_POINTS] = message->cloud.static_count;
#endif
    report_presence(message);
    return true;
}
