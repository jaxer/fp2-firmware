#include "dss_frame.h"
#include "dss_bench.h"
#ifdef __TI_COMPILER_VERSION__
#include <string.h>
#endif
#ifdef FP2_RADAR_CAPTURE
#include "dss_capture.h"
#endif

enum {
    CENTER_ELEVATION = FP2_DSS_ELEVATION_BINS / 2,
    HISTORY_WARMUP_FRAMES = FP2_DSS_CLUTTER_FRAMES,
    GROUPED_COVARIANCE_PERIOD = 10,
    CONDITIONED_SAMPLES = FP2_RADAR_ANTENNAS * FP2_DSS_ACTIVE_LOOPS,
};

static const Fp2DssCfarConfig detector = {
    .range_count = FP2_DSS_NORMAL_RANGES,
    .angle_count = FP2_DSS_AZIMUTH_BINS,
    .range_window = 8,
    .range_guard = 7,
    .angle_window = 12,
    .angle_guard = 12,
    .range_skip_low = 4,
    .range_skip_high = 4,
    .angle_skip_low = 2,
    .angle_skip_high = 2,
    .angle_pass = true,
    .peak_filter = true,
    .angle_threshold = 8.0f,
    .sidelobe_fraction = 0.4f,
};

static const Fp2DssPointScale point_scale = {
    .doppler_bins = FP2_DSS_ACTIVE_LOOPS,
    .range_step = 0x1.991e98p-5f,
    .velocity_step = 0x1.437f4ep-3f,
};

#if FP2_DSS_STATIC_COHERENT_CHIRPS > 1
static void average_static(Fp2DssIq16 *samples) {
    // Dense destination always precedes unread source samples, even in-place.
    for (unsigned antenna = 0; antenna < FP2_RADAR_ANTENNAS; ++antenna) {
        for (unsigned block = 0; block < 8; ++block) {
            int32_t imaginary = 0, real = 0;
            for (unsigned chirp = 0; chirp < 8; ++chirp) {
                const Fp2DssIq16 sample = samples[antenna * 64 + block * 8 + chirp];
                imaginary += sample.imaginary;
                real += sample.real;
            }
            samples[antenna * 8 + block] = (Fp2DssIq16){
                .imaginary = (int16_t)(imaginary / 8), .real = (int16_t)(real / 8),
            };
        }
    }
}
#endif

static void range_inverse(Fp2DssWorkspace *workspace, uint16_t range, Fp2DssClutterMode mode,
                          const int8_t *groups, float loading, uint16_t snapshots) {
    static const uint8_t order[FP2_RADAR_ANTENNAS] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
    Fp2DssFrameScratch *scratch = workspace->scratch;
    Fp2DssComplexImRe inverse[FP2_RADAR_ANTENNAS * FP2_RADAR_ANTENNAS];
    FP2_BENCH_BEGIN(condition);
    fp2_dss_cube_condition_range(&workspace->cube, range, mode, &workspace->history,
                                 scratch->conditioned, CONDITIONED_SAMPLES);
    FP2_BENCH_END(condition, FP2_BENCH_CONDITION);
#if FP2_DSS_STATIC_COHERENT_CHIRPS > 1
    FP2_BENCH_BEGIN(average);
    if (snapshots == 8) average_static(scratch->conditioned);
    FP2_BENCH_END(average, FP2_BENCH_AVERAGE);
#endif
    FP2_BENCH_BEGIN(covariance);
    fp2_dss_estimate_covariance(scratch->conditioned, order, groups, FP2_RADAR_ANTENNAS,
                                snapshots, scratch->covariance);
    FP2_BENCH_END(covariance, FP2_BENCH_COVARIANCE);
    FP2_BENCH_BEGIN(pack);
    fp2_dss_pack_covariance(scratch->covariance, FP2_RADAR_ANTENNAS, loading,
                            inverse, scratch->packed);
    FP2_BENCH_END(pack, FP2_BENCH_PACK);
}

static void build_heatmap(Fp2DssWorkspace *workspace, Fp2DssClutterMode mode,
                          const int8_t *groups, uint16_t snapshots) {
    Fp2DssFrameScratch *scratch = workspace->scratch;
    for (uint16_t range = 0; range < FP2_DSS_NORMAL_RANGES; ++range) {
        range_inverse(workspace, range, mode, groups, 0.01f, snapshots);
        FP2_BENCH_BEGIN(spectrum);
        scratch->range_peaks[range] = fp2_dss_range_angle_spectrum(
            scratch->packed, scratch->azimuth, FP2_DSS_AZIMUTH_BINS, true,
            FP2_DSS_NORMAL_RANGES, scratch->heatmap + range);
        FP2_BENCH_END(spectrum, FP2_BENCH_SPECTRUM);
    }
}

static size_t detect_points(Fp2DssWorkspace *workspace, const float *thresholds,
                            Fp2DssClutterMode mode, Fp2RadarPoint *points, size_t capacity,
                            const Fp2RadarPoint *prior, size_t prior_count, uint16_t *last_range) {
    Fp2DssFrameScratch *scratch = workspace->scratch;
    FP2_BENCH_BEGIN(cfar);
    const size_t hits = fp2_dss_cfar(&detector, scratch->heatmap, thresholds, scratch->range_peaks,
                                     scratch->hits, FP2_DSS_FRAME_POINTS);
    FP2_BENCH_END(cfar, FP2_BENCH_CFAR);
#if !FP2_DSS_STATIC_PROPOSAL_FILTER
    (void)prior;
    (void)prior_count;
#endif
    uint16_t previous_range = FP2_DSS_NORMAL_RANGES;
    size_t count = 0;
    for (size_t i = 0; i < hits && count < capacity; ++i) {
        const Fp2DssCfarHit *hit = &scratch->hits[i];
#if FP2_DSS_STATIC_PROPOSAL_FILTER
        Fp2DssCfarHit selected;
        if (prior) {
            if (i == 4) break;
            size_t best = hits;
            float score = 0.0f;
            for (size_t j = 0; j < hits; ++j) {
                if (scratch->hits[j].snr > score) {
                    best = j;
                    score = scratch->hits[j].snr;
                }
            }
            if (best == hits) break;
            selected = scratch->hits[best];
            scratch->hits[best].snr = -1.0f;
            hit = &selected;
        }
#endif
        if (hit->range != previous_range) {
            // Fine direction has its own diagonal loading, separate from the coarse scan's.
            range_inverse(workspace, hit->range, mode, NULL, 0.03f, FP2_DSS_ACTIVE_LOOPS);
            previous_range = hit->range;
        }

        Fp2DssDirection direction;
        FP2_BENCH_COUNT(FP2_BENCH_FINE_ATTEMPTS);
#ifdef FP2_RADAR_BENCH
        if (prior) ++fp2_dss_bench[FP2_BENCH_EXTRA_ATTEMPTS];
#endif
        FP2_BENCH_BEGIN(direction);
        if (!fp2_dss_estimate_direction(&fp2_dss_normal_grid, hit->angle, scratch->packed,
                                        scratch->azimuth + hit->angle * FP2_RADAR_ANTENNAS,
                                        scratch->elevation, FP2_DSS_ELEVATION_BINS, true,
                                        scratch->fine_peaks, scratch->weights, &direction)) {
            FP2_BENCH_END(direction, FP2_BENCH_DIRECTION);
            continue;
        }
        FP2_BENCH_END(direction, FP2_BENCH_DIRECTION);
        FP2_BENCH_BEGIN(beamform);
        fp2_dss_beamform_chirps(scratch->conditioned, scratch->weights, FP2_RADAR_ANTENNAS,
                                FP2_DSS_ACTIVE_LOOPS, scratch->beamformed);
        FP2_BENCH_END(beamform, FP2_BENCH_BEAMFORM);
        FP2_BENCH_BEGIN(doppler);
        fp2_dss_doppler_fft(scratch->beamformed, FP2_DSS_ACTIVE_LOOPS, scratch->twiddles,
                            scratch->spectrum);
        const Fp2DssDetection detection = {
            .range_bin = hit->range,
            .doppler_bin = fp2_dss_doppler_power(scratch->spectrum, FP2_DSS_ACTIVE_LOOPS,
                                                 scratch->doppler_power),
            .azimuth = direction.azimuth,
            .elevation = direction.elevation,
            .score = hit->snr,
        };
        FP2_BENCH_END(doppler, FP2_BENCH_DOPPLER);
#if FP2_DSS_STATIC_PROPOSAL_FILTER
        if (prior) {
            // A valid moving/covered peak explains the view: do not hunt its
            // weaker neighbours after rejecting it. Only projection failures
            // may consume another of the four bounded attempts.
            if (detection.doppler_bin != 0) break;
            const float range = hit->range * point_scale.range_step;
            size_t j = 0;
            for (; j < prior_count; ++j) {
                const float dr = range - prior[j].range;
                const float da = direction.azimuth - prior[j].azimuth;
                if (dr >= -0.35f && dr <= 0.35f && da >= -0.2f && da <= 0.2f) break;
            }
            if (j != prior_count) break;
        }
#endif
        FP2_BENCH_BEGIN(format);
        fp2_dss_format_point(&point_scale, &detection, &points[count++]);
        FP2_BENCH_END(format, FP2_BENCH_FORMAT);
#if FP2_DSS_STATIC_PROPOSAL_FILTER
        if (prior) break;
#endif
    }
    if (last_range) *last_range = previous_range < FP2_DSS_NORMAL_RANGES ?
        previous_range : FP2_DSS_NORMAL_RANGES - 1;
    return count;
}

static bool valid_frame(const Fp2DssWorkspace *workspace, Fp2DssClutterMode sensitivity,
                         uint32_t point_address) {
    if (!workspace || !workspace->scratch || !workspace->cube.bins ||
        workspace->cube.range_count != FP2_DSS_NORMAL_RANGES ||
        workspace->cube.loop_count != FP2_DSS_ADC_LOOPS ||
        workspace->cube.antenna_count != FP2_RADAR_ANTENNAS ||
        workspace->cube.layout != FP2_DSS_CUBE_RANGE_MAJOR ||
        workspace->cube.capacity < FP2_DSS_NORMAL_RANGES * FP2_RADAR_ANTENNAS * FP2_DSS_ADC_LOOPS ||
        workspace->history.plane_samples != FP2_DSS_NORMAL_RANGES * FP2_RADAR_ANTENNAS ||
        workspace->history.oldest >= FP2_DSS_CLUTTER_FRAMES ||
        (unsigned)sensitivity > FP2_DSS_CLUTTER_FRAME_HISTORY) {
        return false;
    }
    const Fp2RadarFrameDescriptor banks = {
        .dss_address = point_address,
        .dynamic_count = 2 * FP2_DSS_FRAME_POINTS,
    };
    Fp2RadarPointSpan span;
    return fp2_radar_point_span(&banks, &span);
}

bool fp2_dss_process_frame(Fp2DssWorkspace *workspace, const Fp2RadarAntennaConfig *antenna,
                            Fp2DssClutterMode sensitivity, uint32_t frame_number,
                            uint32_t point_address, Fp2RadarFrameDescriptor *frame) {
    if (!antenna || !frame || !valid_frame(workspace, sensitivity, point_address)) {
        return false;
    }
    Fp2DssFrameScratch *scratch = workspace->scratch;
    const uint32_t slot = frame_number & 1;
    Fp2RadarPoint *points = scratch->points.slots[slot];
#ifdef __TI_COMPILER_VERSION__
    // Shared records are five IEEE floats (20 bytes, asserted by dss_points.c).
    // TI's size-oriented block clear saves code and the scalar zero-store loop.
    memset(points, 0, sizeof(scratch->points.slots[0]));
#else
    for (size_t i = 0; i < FP2_DSS_FRAME_POINTS; ++i) points[i] = (Fp2RadarPoint){0};
#endif
    float thresholds[FP2_DSS_NORMAL_RANGES];
    // Populate the complete range grid: the retained LUT has only 180 nonzero
    // entries, although CFAR scans through bin 207. Keep the same noise gate
    // at far ranges instead of accepting every positive-power range candidate.
    for (size_t i = 0; i < FP2_DSS_NORMAL_RANGES; ++i) {
        thresholds[i] = 5.0f;
    }
    FP2_BENCH_BEGIN(tables);
    fp2_dss_normal_steering(antenna, scratch->azimuth, scratch->elevation);
    fp2_dss_doppler_twiddles(FP2_DSS_ACTIVE_LOOPS, scratch->twiddles, FP2_DSS_ACTIVE_LOOPS);
    const Fp2DssComplexImRe *center = scratch->elevation + CENTER_ELEVATION * FP2_RADAR_ANTENNAS;
    fp2_dss_rotate_steering(scratch->azimuth, center, FP2_DSS_AZIMUTH_BINS);
    FP2_BENCH_END(tables, FP2_BENCH_TABLES);
    const int8_t *groups = frame_number % GROUPED_COVARIANCE_PERIOD == 0 ?
        antenna->geometry.elevation : NULL;
    FP2_BENCH_BEGIN(dynamic_map);
    build_heatmap(workspace, sensitivity,
                  sensitivity == FP2_DSS_CLUTTER_FRAME_HISTORY ? groups : NULL, FP2_DSS_ACTIVE_LOOPS);
    FP2_BENCH_END(dynamic_map, FP2_BENCH_DYNAMIC_MAP);
    // Rebuild the fine-search table in place. A second 203-row copy would exceed L2.
    fp2_dss_normal_azimuth(antenna, scratch->azimuth);
    FP2_BENCH_BEGIN(dynamic_detect);
    const size_t dynamic = detect_points(workspace, thresholds, sensitivity, points,
                                         FP2_DSS_FRAME_POINTS, NULL, 0, NULL);
    FP2_BENCH_END(dynamic_detect, FP2_BENCH_DYNAMIC_DETECT);

    fp2_dss_rotate_steering(scratch->azimuth, center, FP2_DSS_AZIMUTH_BINS);
    size_t stationary = 0;
    uint16_t preserved_range;
    for (unsigned scan = 0; scan < 1u + (FP2_DSS_STATIC_ELEVATION_GROUPS || FP2_DSS_STATIC_COHERENT_CHIRPS > 1); ++scan) {
#if FP2_DSS_STATIC_ELEVATION_GROUPS || FP2_DSS_STATIC_COHERENT_CHIRPS > 1
        if (scan) {
            if (frame_number <= HISTORY_WARMUP_FRAMES) break;
            // Supplement the primary view; never replace the coherent scan.
            groups = FP2_DSS_STATIC_ELEVATION_GROUPS ? antenna->geometry.elevation : NULL;
            fp2_dss_rotate_steering(scratch->azimuth, center, FP2_DSS_AZIMUTH_BINS);
        }
#endif
        FP2_BENCH_BEGIN(static_map);
        build_heatmap(workspace, FP2_DSS_CLUTTER_FRAME_HISTORY, groups,
                      scan ? FP2_DSS_ACTIVE_LOOPS / FP2_DSS_STATIC_COHERENT_CHIRPS : FP2_DSS_ACTIVE_LOOPS);
        FP2_BENCH_END(static_map, scan ? FP2_BENCH_EXTRA_MAP : FP2_BENCH_STATIC_MAP);
        if (frame_number > HISTORY_WARMUP_FRAMES) {
            fp2_dss_normal_azimuth(antenna, scratch->azimuth);
            FP2_BENCH_BEGIN(static_detect);
            size_t added = detect_points(workspace, thresholds, FP2_DSS_CLUTTER_FRAME_HISTORY,
                                        points + dynamic + stationary,
                                        FP2_DSS_FRAME_POINTS - dynamic - stationary,
                                        scan ? points : NULL, dynamic + stationary,
                                        scan ? NULL : &preserved_range);
            FP2_BENCH_END(static_detect, scan ? FP2_BENCH_EXTRA_DETECT : FP2_BENCH_STATIC_DETECT);
#ifdef FP2_RADAR_BENCH
            if (scan) fp2_dss_bench[FP2_BENCH_EXTRA_POINTS] = (uint32_t)added;
#endif
#if (FP2_DSS_STATIC_ELEVATION_GROUPS || FP2_DSS_STATIC_COHERENT_CHIRPS > 1) && !FP2_DSS_STATIC_PROPOSAL_FILTER
            if (scan) {
                // The same coarse cell has identical full-covariance direction
                // and Doppler in both views. Keep the first score and position.
                size_t write = dynamic + stationary;
                const size_t end = write + added;
                for (size_t read = write; read < end; ++read) {
                    size_t prior = dynamic;
                    for (; prior < write; ++prior) {
                        if (points[read].range == points[prior].range &&
                            points[read].azimuth == points[prior].azimuth &&
                            points[read].elevation == points[prior].elevation) break;
                    }
                    if (prior == write) points[write++] = points[read];
                }
                added = write - dynamic - stationary;
            }
#endif
            stationary += added;
#if FP2_DSS_STATIC_ELEVATION_GROUPS || FP2_DSS_STATIC_COHERENT_CHIRPS > 1
            if (scan) {
                // Sensitivity zero deliberately reuses this buffer next frame.
                // Recreate the primary scan's final 64 snapshots, before the
                // history commit, so the extra view cannot perturb that state.
                fp2_dss_cube_condition_range(&workspace->cube, preserved_range,
                    FP2_DSS_CLUTTER_FRAME_HISTORY, &workspace->history,
                    scratch->conditioned, CONDITIONED_SAMPLES);
            }
#endif
        }
    }
#ifdef FP2_RADAR_CAPTURE
    const Fp2RadarFrameDescriptor captured = {
        .dss_address = point_address + slot * sizeof(scratch->points.slots[0]),
        .dynamic_count = (uint32_t)dynamic,
        .static_count = (uint32_t)stationary,
        .frame_number = frame_number,
    };
    fp2_dss_capture_after(workspace, antenna, sensitivity, &captured);
#endif
    FP2_BENCH_BEGIN(history);
    fp2_dss_clutter_commit(&workspace->history, &workspace->cube);
    FP2_BENCH_END(history, FP2_BENCH_HISTORY);
#ifdef FP2_RADAR_BENCH
    fp2_dss_bench[FP2_BENCH_DYNAMIC_POINTS] = (uint32_t)dynamic;
    fp2_dss_bench[FP2_BENCH_STATIC_POINTS] = (uint32_t)stationary;
#endif
    *frame = (Fp2RadarFrameDescriptor){
        .dss_address = point_address + slot * sizeof(scratch->points.slots[0]),
        .dynamic_count = (uint32_t)dynamic,
        .static_count = (uint32_t)stationary,
        .frame_number = frame_number,
    };
    return true;
}
