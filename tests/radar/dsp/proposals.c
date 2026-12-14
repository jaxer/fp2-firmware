/* Exercise supplemental admission decisions with controlled CFAR/projection
   results; the real point formatter and original frame code are linked. */
#define FP2_DSS_STATIC_ELEVATION_GROUPS 1
#define FP2_DSS_STATIC_COHERENT_CHIRPS 8
#define FP2_DSS_STATIC_PROPOSAL_FILTER 1
#define fp2_dss_cfar test_cfar
#define fp2_dss_estimate_direction test_direction
#define fp2_dss_doppler_power test_doppler
#include "dss_frame.c"
#undef fp2_dss_cfar
#undef fp2_dss_estimate_direction
#undef fp2_dss_doppler_power
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

static Fp2DssCfarHit candidates[8];
static size_t candidate_count;
static unsigned attempts, failures;
static uint16_t doppler;

size_t test_cfar(const Fp2DssCfarConfig *config, const float *heatmap, const float *thresholds,
                const float *peaks, Fp2DssCfarHit *out, size_t capacity) {
    (void)config; (void)heatmap; (void)thresholds; (void)peaks;
    assert(capacity >= candidate_count);
    memcpy(out, candidates, sizeof(*out) * candidate_count);
    return candidate_count;
}
bool test_direction(const Fp2DssDirectionGrid *grid, uint16_t coarse,
                    const Fp2DssComplexImRe *packed, const Fp2DssComplexImRe *azimuth,
                    const Fp2DssComplexImRe *elevation, uint16_t count, bool inverted,
                    float *spectrum, Fp2DssAntennaWeight *weights, Fp2DssDirection *direction) {
    (void)grid; (void)coarse; (void)packed; (void)azimuth; (void)elevation;
    (void)count; (void)inverted; (void)spectrum; (void)weights;
    ++attempts;
    *direction = (Fp2DssDirection){0};
    return attempts > failures;
}
uint16_t test_doppler(const Fp2DssComplex *spectrum, uint16_t count, float *power) {
    (void)spectrum; (void)count; (void)power;
    return doppler;
}

int main(void) {
    Fp2DssWorkspace workspace = {0};
    workspace.scratch = calloc(1, sizeof(*workspace.scratch));
    assert(workspace.scratch);
    Fp2RadarPoint prior = {.range = 9}, output[8];
    float thresholds[212] = {0};
    candidate_count = 8;
    for (unsigned i = 0; i < 8; ++i)
        candidates[i] = (Fp2DssCfarHit){.range = (uint16_t)(30+i), .angle = 100, .snr = (float)i+1};
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 8, &prior, 1, NULL) == 1);
    assert(attempts == 1 && output[0].range == 37 * point_scale.range_step && output[0].snr == 64);
    attempts = 0; failures = 7;
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 8, &prior, 1, NULL) == 0);
    assert(attempts == 4); /* Hard fine-work cap, including failed projections. */
    attempts = 0; failures = 3;
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 8, &prior, 1, NULL) == 1);
    assert(attempts == 4 && output[0].snr == 40);
    attempts = failures = 0; doppler = 1;
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 8, &prior, 1, NULL) == 0);
    assert(attempts == 1); /* Never hunt a mover's weaker neighbours. */
    attempts = doppler = 0; prior.range = 37 * point_scale.range_step;
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 8, &prior, 1, NULL) == 0);
    assert(attempts == 1); /* Same rule for an already covered peak. */
    attempts = 0;
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 0, &prior, 1, NULL) == 0);
    assert(attempts == 0);
    attempts = 0;
    assert(detect_points(&workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY, output, 8, NULL, 0, NULL) == 8);
    assert(attempts == 8); /* Original scans preserve order and multiplicity. */
    free(workspace.scratch);
    puts("Bounded supplemental proposals: all decision and work caps pass");
}
