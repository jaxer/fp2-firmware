#include "mss_fall.h"

// Maintenance contract: this is one fall-policy/numerics translation unit.
// Projection, ordered association, slot reuse, feature windows and decision
// history share the public caller-owned state in mss_fall.h. Allocation order
// and retained backing-slot flags are observable; do not zero/reorder them as
// cleanup. Preserve the float/double comparisons and rounded trig table (axis
// residues included), not a newly evaluated sinf/cosf approximation. Separate
// objects or a new opaque state ABI change inlining and call order.

#include <float.h>
#include <math.h>
#include <string.h>

// sin(n degrees) for the first quadrant, rounded to binary32. Reflecting
// these values gives both angle tables apart from the axis values handled
// explicitly below.
static const float fall_sine_quadrant[] = {
    0x0.0p+0f, 0x1.1df0b2p-6f, 0x1.1de58cp-5f, 0x1.acbc74p-5f, 0x1.1db8f6p-4f,
    0x1.64fd6cp-4f, 0x1.ac260ap-4f, 0x1.f32d44p-4f, 0x1.1d06cap-3f, 0x1.4060b6p-3f,
    0x1.63a1a8p-3f, 0x1.86c6dep-3f, 0x1.a9cd9ap-3f, 0x1.ccb324p-3f, 0x1.ef74c0p-3f,
    0x1.0907dcp-2f, 0x1.1a40aep-2f, 0x1.2b637cp-2f, 0x1.3c6ef4p-2f, 0x1.4d61bep-2f,
    0x1.5e3a88p-2f, 0x1.6ef802p-2f, 0x1.7f98dep-2f, 0x1.901bd2p-2f, 0x1.a07f92p-2f,
    0x1.b0c2d8p-2f, 0x1.c0e45ep-2f, 0x1.d0e2e2p-2f, 0x1.e0bd28p-2f, 0x1.f071eep-2f,
    0x1.000000p-1f, 0x1.07b312p-1f, 0x1.0f5194p-1f, 0x1.16daeep-1f, 0x1.1e4e88p-1f,
    0x1.25abd0p-1f, 0x1.2cf230p-1f, 0x1.34211ap-1f, 0x1.3b37fcp-1f, 0x1.423648p-1f,
    0x1.491b76p-1f, 0x1.4fe6f8p-1f, 0x1.56984ap-1f, 0x1.5d2ee4p-1f, 0x1.63aa44p-1f,
    0x1.6a09e6p-1f, 0x1.704d4ep-1f, 0x1.7673fep-1f, 0x1.7c7d7ap-1f, 0x1.82694cp-1f,
    0x1.8836fap-1f, 0x1.8de614p-1f, 0x1.937626p-1f, 0x1.98e6c0p-1f, 0x1.9e377ap-1f,
    0x1.a367e6p-1f, 0x1.a8779cp-1f, 0x1.ad663ap-1f, 0x1.b2335cp-1f, 0x1.b6dea2p-1f,
    0x1.bb67aep-1f, 0x1.bfce28p-1f, 0x1.c411b4p-1f, 0x1.c83202p-1f, 0x1.cc2ebcp-1f,
    0x1.d00794p-1f, 0x1.d3bc3ap-1f, 0x1.d74c6ap-1f, 0x1.dab7d8p-1f, 0x1.ddfe40p-1f,
    0x1.e11f64p-1f, 0x1.e41b02p-1f, 0x1.e6f0e2p-1f, 0x1.e9a0c6p-1f, 0x1.ec2a7ep-1f,
    0x1.ee8dd4p-1f, 0x1.f0ca9ap-1f, 0x1.f2e0a2p-1f, 0x1.f4cfc4p-1f, 0x1.f697d6p-1f,
    0x1.f838b8p-1f, 0x1.f9b24ap-1f, 0x1.fb046ap-1f, 0x1.fc2f02p-1f, 0x1.fd31fap-1f,
    0x1.fe0d3cp-1f, 0x1.fec0b8p-1f, 0x1.ff4c5ep-1f, 0x1.ffb028p-1f, 0x1.ffec0ap-1f,
    0x1.000000p+0f,
};

static float sine_degrees(int degree) {
    if (degree == 180) {
        return 0x1.195016p-53f;
    }
    const unsigned magnitude = (unsigned)(degree < 0 ? -degree : degree);
    const float sample = fall_sine_quadrant[magnitude <= 90 ? magnitude : 180 - magnitude];
    return degree < 0 ? -sample : sample;
}

static float cosine_degrees(int degree) {
    const int magnitude = degree < 0 ? -degree : degree;
    return magnitude == 90 ? 0x1.195016p-54f : sine_degrees(90 - magnitude);
}

static bool interpolate_angle(float radians, float *sine, float *cosine) {
    const float angle = 57.2957763671875f * radians;
    const float index = angle + 179.0f;
    if (!(index >= 0.0f && index < 359.0f)) {
        return false;
    }
    const int degree = (int)index - 179;
    float fraction = angle - (float)(int)angle;
    if (angle <= 0.0f) {
        // Exact nonpositive integer angles use the upper sample.
        fraction = 1.0f + fraction;
    }
    const float sin_start = sine_degrees(degree);
    const float cos_start = cosine_degrees(degree);
    *sine = sin_start + (sine_degrees(degree + 1) - sin_start) * fraction;
    *cosine = cos_start + (cosine_degrees(degree + 1) - cos_start) * fraction;
    return true;
}

size_t fp2_radar_fall_project_points(Fp2RadarFallCandidate *output,
                                     const Fp2RadarPoint *points, size_t count,
                                     size_t dynamic_count, float minimum_vertical_range) {
    if (count > FP2_RADAR_FRAME_POINTS || dynamic_count > count || (count != 0 && (!output || !points))) {
        return 0;
    }
    size_t accepted = 0;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarPoint *point = &points[i];
        float az_sin, az_cos, el_sin, el_cos;
        if (!interpolate_angle(point->azimuth, &az_sin, &az_cos) ||
            !interpolate_angle(point->elevation, &el_sin, &el_cos)) {
            continue;
        }
        const float range = point->range * el_cos;
        const float z = az_cos * range;
        if (fabsf(z) < minimum_vertical_range) {
            continue;
        }
        const float x = az_sin * -range;
        const float y = -point->range * el_sin;
        if (x > 2.0f || x < -2.0f || y > 2.0f || y < -2.0f) {
            continue;
        }
        const float velocity = point->radial_velocity * el_cos;
        Fp2RadarFallCandidate *candidate = &output[accepted++];
        candidate->cartesian = (Fp2RadarCartesianPoint){
            .x = x, .y = y, .vx = az_sin * velocity, .vy = point->radial_velocity * el_sin,
            .z = z, .vz = az_cos * velocity,
        };
        candidate->polar = *point;
        candidate->polar.snr = (float)(0.01 * (double)point->snr);
        candidate->kind = i < dynamic_count;
    }
    return accepted;
}

static bool claim_fall_points(Fp2RadarFallAssignment *assignments,
                              const Fp2RadarFallCandidate *candidates, size_t count,
                              const Fp2RadarFallTrackGate *track, bool primary,
                              float match_limit, float reserve_limit) {
    const float x = primary ? track->predicted_x : track->last_x;
    const float y = primary ? track->predicted_y : track->last_y;
    bool claimed = false;
    for (size_t i = 0; i < count; ++i) {
        Fp2RadarFallAssignment *assignment = &assignments[i];
        const float dx = x - candidates[i].cartesian.x;
        const float dy = y - candidates[i].cartesian.y;
        const float distance = dy * dy + dx * dx;
        const bool inside_match = distance < match_limit;
        if (inside_match && distance < assignment->distance_squared) {
            if (primary) {
                assignment->reassigned = assignment->owner < FP2_RADAR_POINT_RESERVED;
            }
            assignment->owner = track->id;
            assignment->distance_squared = distance;
            claimed = true;
        }
        if ((primary || inside_match) && distance < reserve_limit &&
            assignment->owner > FP2_RADAR_POINT_RESERVED) {
            assignment->owner = FP2_RADAR_POINT_RESERVED;
        }
    }
    return claimed;
}

void fp2_radar_fall_associate(Fp2RadarFallAssignment *assignments,
                              const Fp2RadarFallCandidate *candidates, size_t count,
                              Fp2RadarFallTrackGate *tracks, size_t track_count,
                              float match_radius, float reserve_radius) {
    for (size_t i = 0; i < count; ++i) {
        assignments[i].owner = FP2_RADAR_POINT_UNASSIGNED;
        assignments[i].distance_squared = FLT_MAX;
    }
    const float match_limit = match_radius * match_radius;
    const float reserve_limit = reserve_radius * reserve_radius;
    for (size_t i = 0; i < track_count; ++i) {
        Fp2RadarFallTrackGate *track = &tracks[i];
        track->used_last_position = !claim_fall_points(assignments, candidates, count, track,
                                                       true, match_limit, reserve_limit);
        if (track->used_last_position) {
            claim_fall_points(assignments, candidates, count, track, false, match_limit, reserve_limit);
        }
    }
}

bool fp2_radar_fall_predict(const Fp2RadarMotionModel *model, Fp2RadarFallFilter *track) {
    Fp2RadarPrediction prediction;
    fp2_radar_predict(model, track->estimate.state, &track->estimate.covariance, &prediction);
    memcpy(track->predicted, prediction.state, sizeof(track->predicted));
    const float determinant = fp2_radar_invert_innovation(&prediction.innovation_covariance,
                                                           &track->innovation_inverse);
    // A track without moving points keeps its previous covariance, even though
    // its next position and inverse innovation are computed every frame.
    if (track->dynamic_points != 0) {
        track->estimate.covariance = prediction.covariance;
        track->innovation_covariance = prediction.innovation_covariance;
    }
    return fabsf(determinant) > 0x1p-23f;
}

static void order_fall_observations(const uint16_t *input,
                                    const Fp2RadarFallCandidate *candidates, const float *predicted,
                                    uint16_t *indices, size_t count) {
    float distances[FP2_RADAR_FRAME_POINTS];
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarCartesianPoint *point = &candidates[input[i]].cartesian;
        const float dx = predicted[0] - point->x;
        const float dy = predicted[1] - point->y;
        distances[i] = dx * dx + dy * dy;
    }
    for (size_t i = 0; i < count; ++i) {
        size_t nearest = i;
        float distance = FLT_MAX;
        for (size_t j = 0; j < count; ++j) {
            if (distances[j] < distance) {
                nearest = j;
                distance = distances[j];
            }
        }
        indices[i] = input[nearest];
        distances[nearest] = FLT_MAX;
    }
}

size_t fp2_radar_fall_update_track(const Fp2RadarMotionModel *model, Fp2RadarFallFilter *track,
                                    const Fp2RadarFallCandidate *candidates,
                                    const Fp2RadarFallAssignment *assignments, size_t count,
                                    uint8_t id, uint16_t indices[FP2_RADAR_FRAME_POINTS]) {
    if (count > FP2_RADAR_FRAME_POINTS || (count != 0 && (!candidates || !assignments || !indices))) {
        return 0;
    }
    Fp2RadarTrackObservations observations = {0};
    size_t assigned = 0;
    for (size_t i = 0; i < count; ++i) {
        if (assignments[i].owner != id) {
            continue;
        }
        const Fp2RadarFallCandidate *candidate = &candidates[i];
        observations.indices[assigned++] = (uint16_t)i;
        observations.replaced_count += assignments[i].reassigned;
        if (candidate->kind == 1) {
            ++observations.dynamic_count;
        } else {
            ++observations.static_count;
            if (observations.dynamic_count >= 2) {
                continue;
            }
        }
        const Fp2RadarCartesianPoint *point = &candidate->cartesian;
        const float values[] = {point->x, point->y, point->vx, point->vy};
        const float snr = candidate->polar.snr;
        const double weight = exp(-(double)assignments[i].distance_squared);
        for (size_t axis = 0; axis < FP2_RADAR_TRACK_DIMENSIONS; ++axis) {
            observations.score_sum[axis] = (float)((double)observations.score_sum[axis] + weight * values[axis]);
            observations.snr_sum[axis] = (float)((double)observations.snr_sum[axis] + (double)snr * values[axis]);
        }
        observations.weight = (float)(weight + observations.weight);
        observations.snr += snr;
        observations.height_sum += point->z;
    }
    order_fall_observations(observations.indices, candidates, track->predicted, indices, assigned);
    track->dynamic_points = observations.dynamic_count;
    track->static_points = observations.static_count;
    if (track->dynamic_points >= 2) {
        track->vertical_range = observations.height_sum / (float)track->dynamic_points;
    }

    Fp2RadarPrediction prediction = {.covariance = track->estimate.covariance};
    memcpy(prediction.state, track->predicted, sizeof(prediction.state));
    ++track->age;
    if (fp2_radar_form_centroid(&prediction, &observations, 0.3f, track->measurement)) {
        const float vx = track->measurement[2];
        const float vy = track->measurement[3];
        track->measured_speed = sqrtf(vy * vy + vx * vx);
        track->measurement_strength = observations.replaced_count ? observations.weight : observations.snr;
        track->observation_missing = observations.dynamic_count == 0 && observations.static_count < 15 &&
                                     fabsf(track->measured_speed) < 0.04f;
        track->moving_updates += observations.dynamic_count != 0;
        track->missed = 0;
    } else {
        track->observation_missing = true;
        ++track->missed;
    }
    if (track->observation_missing) {
        memcpy(track->measurement, track->predicted, sizeof(track->measurement));
    }
    if (track->dynamic_points >= 2) {
        fp2_radar_correct(model, &prediction, &track->innovation_inverse, track->measurement,
                          track->dynamic_points, 0, &track->estimate);
    } else {
        memcpy(track->measurement, track->estimate.state, sizeof(track->measurement));
        memcpy(track->estimate.state, track->last, sizeof(track->last));
    }
    const float x = track->estimate.state[0];
    const float y = track->estimate.state[1];
    track->position_range = sqrtf(y * y + x * x);
    if (track->dynamic_points != 0) {
        memcpy(track->last, track->estimate.state, sizeof(track->last));
    }
    if (assigned == 0) {
        track->estimate.state[2] = 0.0f;
        track->estimate.state[3] = 0.0f;
    }
    return assigned;
}

void fp2_radar_fall_confirm_track(Fp2RadarFallTrackStartup *startup, const Fp2RadarFallFilter *track,
                                  bool tracking_motion) {
    if (startup->confirmed || track->age == 0 || track->age > FP2_RADAR_FALL_TRACK_STARTUP) {
        return;
    }
    const size_t count = (size_t)track->age;
    float *position = startup->position[count - 1];
    position[0] = track->estimate.state[0];
    position[1] = track->estimate.state[1];
    position[2] = track->vertical_range;
    if (count < 5 || !tracking_motion) {
        return;
    }
    for (size_t i = 0; i + 3 < count; ++i) {
        unsigned separated = 0;
        for (size_t j = i + 1; j < count; ++j) {
            const float dx = startup->position[i][0] - startup->position[j][0];
            const float dy = startup->position[i][1] - startup->position[j][1];
            const float dz = startup->position[i][2] - startup->position[j][2];
            separated += (double)((dy * dy + dx * dx) + dz * dz) > 0.09;
        }
        if (separated >= 3) {
            startup->confirmed = true;
            return;
        }
    }
}

bool fp2_radar_fall_track_expired(const Fp2RadarFallTrackStartup *startup, const Fp2RadarFallFilter *track) {
    return track->missed > 10 ||
           (track->age == FP2_RADAR_FALL_TRACK_STARTUP && (track->moving_updates < 3 || !startup->confirmed));
}

typedef struct {
    float center[FP2_RADAR_TRACK_DIMENSIONS];
    float vertical_range;
    uint16_t indices[FP2_RADAR_FRAME_POINTS];
    uint16_t dynamic_points;
    uint16_t static_points;
} FallCluster;

static FallCluster fall_cluster(const Fp2RadarFallCandidate *candidates,
                                const Fp2RadarFallAssignment *assignments,
                                size_t count, size_t dynamic, size_t seed) {
    const Fp2RadarCartesianPoint *first = &candidates[seed].cartesian;
    FallCluster cluster = {
        .center = {first->x, first->y, first->vx, first->vy}, .vertical_range = first->z,
        .indices = {(uint16_t)seed}, .dynamic_points = 1,
    };
    float sum[] = {first->x, first->y, first->vx, first->vy};
    float height_sum = first->z;
    size_t size = 1;
    for (size_t i = seed + 1; i < count; ++i) {
        if (i >= dynamic && cluster.dynamic_points < 6) {
            break;
        }
        const Fp2RadarCartesianPoint *point = &candidates[i].cartesian;
        const float dx = cluster.center[0] - point->x;
        const float dy = cluster.center[1] - point->y;
        const float dz = cluster.vertical_range - point->z;
        if (assignments[i].owner != FP2_RADAR_POINT_UNASSIGNED ||
            !((dy * dy + dx * dx) + dz * dz < 1.0f)) {
            continue;
        }
        cluster.indices[size++] = (uint16_t)i;
        const float scale = 1.0f / (float)size;
        const float state[] = {point->x, point->y, point->vx, point->vy};
        for (size_t axis = 0; axis < FP2_RADAR_TRACK_DIMENSIONS; ++axis) {
            sum[axis] += state[axis];
            cluster.center[axis] = scale * sum[axis];
        }
        height_sum += point->z;
        cluster.vertical_range = height_sum / (float)size;
        cluster.dynamic_points += i < dynamic;
        cluster.static_points += i >= dynamic;
    }
    return cluster;
}

size_t fp2_radar_fall_allocate_track(const Fp2RadarMatrix *initial_covariance,
                                      Fp2RadarFallFilter *track, Fp2RadarFallTrackStartup *startup,
                                      const Fp2RadarFallCandidate *candidates,
                                      const Fp2RadarFallAssignment *assignments, size_t count,
                                      uint16_t indices[FP2_RADAR_FRAME_POINTS]) {
    if (count > FP2_RADAR_FRAME_POINTS || (count != 0 && (!candidates || !assignments || !indices))) {
        return 0;
    }
    size_t dynamic = 0;
    while (dynamic < count && candidates[dynamic].kind == 1) {
        ++dynamic;
    }
    FallCluster best;
    size_t best_size = 0;
    for (size_t seed = 0; seed < dynamic; ++seed) {
        if (assignments[seed].owner != FP2_RADAR_POINT_UNASSIGNED) {
            continue;
        }
        const FallCluster cluster = fall_cluster(candidates, assignments, count, dynamic, seed);
        const size_t size = cluster.dynamic_points + cluster.static_points;
        if (cluster.static_points >= 12 && size > best_size) {
            best = cluster;
            best_size = size;
        }
    }
    if (best_size == 0) {
        return 0;
    }

    memcpy(track->measurement, best.center, sizeof(track->measurement));
    memcpy(track->predicted, best.center, sizeof(track->predicted));
    memcpy(track->estimate.state, best.center, sizeof(track->estimate.state));
    track->estimate.covariance = *initial_covariance;
    track->estimate.gain = (Fp2RadarMatrix){0};
    track->age = 1;
    track->missed = 0;
    track->moving_updates = 0;
    // The rolling height guides clustering. The seed retains its own height
    // in the initial track record until the first supported correction.
    track->vertical_range = candidates[best.indices[0]].cartesian.z;
    track->dynamic_points = best.dynamic_points;
    track->static_points = best.static_points;
    track->observation_missing = false;
    *startup = (Fp2RadarFallTrackStartup){.report_x = best.center[0], .report_y = best.center[1]};
    fp2_radar_fall_confirm_track(startup, track, false);
    order_fall_observations(best.indices, candidates, best.center, indices, best_size);
    return best_size;
}

static bool fall_report_position_allowed(float x, float y, uint32_t mount, const uint8_t *room_mask) {
    return x >= -1.5f && x <= 1.5f && y >= -1.5f && y <= 1.5f &&
           (!room_mask || !fp2_radar_zone_contains(room_mask, mount, x, y + 5.0f));
}

Fp2RadarFallReportResult fp2_radar_fall_report(Fp2RadarFallReportState *state,
    Fp2RadarFallTrackStartup *startup, const Fp2RadarFallFilter *track, uint8_t track_id,
    Fp2RadarFallStatus alarm, bool dsp_presence, uint32_t mount, const uint8_t *room_mask) {
    bool live = false;
    if (track && startup->confirmed && (track->moving_updates >= 3 || track->age >= FP2_RADAR_FALL_TRACK_STARTUP)) {
        const float x = track->estimate.state[0];
        const float y = track->estimate.state[1];
        if (fall_report_position_allowed(x, y, mount, room_mask)) {
            startup->report_x = x;
            startup->report_y = y;
        }
        const float held_x = startup->report_x;
        const float held_y = startup->report_y;
        live = fall_report_position_allowed(held_x, held_y, mount, room_mask);
        if (live) {
            state->report = (Fp2RadarFallReport){
                .target = {.x = held_x, .y = held_y, .snr_statistic = track->measurement_strength},
                .age = (uint32_t)track->age, .vertical_range = track->vertical_range,
                .alarm = alarm, .track_id = track_id,
            };
            state->has_report = true;
            if (alarm == FP2_RADAR_FALL_CLEAR) {
                state->classifier_initialized = false;
            }
        }
    }
    if (dsp_presence) {
        state->presence_held |= live;
        if (state->presence_held && state->has_report) {
            state->report.held = !live;
            return FP2_RADAR_FALL_REPORT_TARGET;
        }
        return FP2_RADAR_FALL_REPORT_EMPTY;
    }
    if (state->presence_held) {
        state->presence_held = false;
        state->classifier_initialized = false;
        if (live) {
            return FP2_RADAR_FALL_REPORT_RELEASE_TRACK;
        }
    }
    return FP2_RADAR_FALL_REPORT_EMPTY;
}

size_t fp2_radar_fall_select_points(Fp2RadarFallPoint output[FP2_RADAR_FALL_POINTS],
                                    const Fp2RadarFallCandidate *candidates, size_t candidate_count,
                                    const uint16_t *indices, size_t assigned_count,
                                    float installation_height) {
    if (assigned_count > FP2_RADAR_FRAME_POINTS || (assigned_count != 0 && (!output || !candidates || !indices))) {
        return 0;
    }
    for (size_t i = 0; i < assigned_count; ++i) {
        if (indices[i] >= candidate_count) {
            return 0;
        }
    }
    bool excluded[FP2_RADAR_FRAME_POINTS] = {false};
    for (size_t i = 0; i + 1 < assigned_count; ++i) {
        if (excluded[i]) {
            continue;
        }
        const Fp2RadarPoint *point = &candidates[indices[i]].polar;
        // A point first encountered here still suppresses duplicates when
        // its own vertical range is below the admission limit.
        excluded[i] = candidates[indices[i]].cartesian.z < 0.5f;
        for (size_t j = i + 1; j < assigned_count; ++j) {
            const Fp2RadarFallCandidate *other = &candidates[indices[j]];
            if (other->cartesian.z < 0.5f ||
                ((double)fabsf(point->range - other->polar.range) < 0.0001 &&
                 (double)fabsf(point->azimuth - other->polar.azimuth) < 0.0001 &&
                 (double)fabsf(point->elevation - other->polar.elevation) < 0.0001)) {
                excluded[j] = true;
            }
        }
    }
    size_t count = 0;
    for (size_t i = 0; i < assigned_count && count < FP2_RADAR_FALL_POINTS; ++i) {
        const Fp2RadarFallCandidate *candidate = &candidates[indices[i]];
        const float range = candidate->cartesian.z;
        if (excluded[i] || range < 0.5f || installation_height - range > 2.0f) {
            continue;
        }
        output[count++] = (Fp2RadarFallPoint){.kind = candidate->kind, .range = range};
    }
    return count;
}

static float mean_range(float sum, uint32_t count) {
    return (float)((double)sum / (double)count);
}

void fp2_radar_fall_window_init(Fp2RadarFallWindow *window) {
    memset(window, 0, sizeof(*window));
    window->frame_index = -1;
}

static void collect_frame(Fp2RadarFallFrame *frame, const Fp2RadarFallCalibration *calibration,
                          const Fp2RadarFallPoint *points, size_t count, uint32_t original_count) {
    frame->minimum_range = points[0].range;
    frame->maximum_range = points[0].range;
    frame->original_count = original_count;
    frame->count = 0;
    float first_point_sum = 0;
    for (size_t i = 0; i < count; ++i) {
        const float range = points[i].range;
        if (range < frame->minimum_range) {
            frame->minimum_range = range;
        }
        if (range > frame->maximum_range) {
            frame->maximum_range = range;
        }
        // The representative range averages copies of the first observation.
        first_point_sum += points[0].range;
        const float beyond_installation_height = range - calibration->installation_height;
        if (calibration->calibration_samples == 255 && (double)beyond_installation_height > 0.15) {
            continue;
        }
        frame->points[frame->count] = points[i];
        frame->ordered_ranges[frame->count] = range;
        ++frame->count;
    }
    frame->representative_range = mean_range(first_point_sum, (uint32_t)count);
}

static void sort_ranges(Fp2RadarFallFrame *frame) {
    // Stable order: equal observations keep their relative position.
    for (size_t end = frame->count; end > 1; --end) {
        for (size_t i = 1; i < end; ++i) {
            if (frame->ordered_ranges[i] < frame->ordered_ranges[i - 1]) {
                const float a = frame->ordered_ranges[i - 1];
                frame->ordered_ranges[i - 1] = frame->ordered_ranges[i];
                frame->ordered_ranges[i] = a;
            }
        }
    }
}

static void calculate_features(Fp2RadarFallWindow *window) {
    Fp2RadarFallFeatures *features = &window->features;
    float total_range = 0;
    float total_minimum_range = 0;
    float far_range_sum = 0;
    float maximum_filtered_range = 0;
    float moving_range_sum = 0;
    float static_range_sum = 0;
    uint32_t far_count = 0;
    uint32_t moving_count = 0;
    uint32_t static_count = 0;
    const float previous_far_mean = features->far_point_mean_range;
    features->minimum_range = window->frames[0].minimum_range;
    features->maximum_range = window->frames[0].maximum_range;

    for (size_t i = 0; i < FP2_RADAR_FALL_WINDOW; ++i) {
        const Fp2RadarFallFrame *frame = &window->frames[i];
        if (frame->minimum_range < features->minimum_range) {
            features->minimum_range = frame->minimum_range;
        }
        if (frame->maximum_range > features->maximum_range) {
            features->maximum_range = frame->maximum_range;
        }
        total_minimum_range += frame->minimum_range;
        for (size_t j = 0; j < frame->count; ++j) {
            const float range = frame->ordered_ranges[j];
            total_range += range;
            if (range > maximum_filtered_range) {
                maximum_filtered_range = range;
            }
            if ((double)(previous_far_mean - range) < 0.7) {
                far_range_sum += range;
                ++far_count;
            }
            const Fp2RadarFallPoint *point = &frame->points[j];
            if (point->kind == 1) {
                moving_range_sum += point->range;
                ++moving_count;
            } else if (point->kind == 0) {
                static_range_sum += point->range;
                ++static_count;
            }
        }
    }
    features->mean_range = mean_range(total_range, window->point_count);
    features->mean_minimum_range = mean_range(total_minimum_range, FP2_RADAR_FALL_WINDOW);
    features->far_point_mean_range = far_count != 0 ? mean_range(far_range_sum, far_count) :
                                    (float)((double)(previous_far_mean + maximum_filtered_range) * 0.5);
    if (moving_count != 0) {
        features->moving_mean_range = mean_range(moving_range_sum, moving_count);
    }
    features->static_mean_range = static_count != 0 ? mean_range(static_range_sum, static_count) : 0;

    float three_nearest_sum = 0;
    float positive_range_sum = 0;
    uint32_t three_nearest_count = 0;
    uint32_t positive_count = 0;
    for (size_t i = 0; i < FP2_RADAR_FALL_WINDOW; ++i) {
        Fp2RadarFallFrame *frame = &window->frames[i];
        sort_ranges(frame);
        const size_t nearest = frame->count < 3 ? frame->count : 3;
        for (size_t j = 0; j < nearest; ++j) {
            three_nearest_sum += frame->ordered_ranges[j];
        }
        three_nearest_count += (uint32_t)nearest;
        for (size_t j = 0; j < frame->count; ++j) {
            const float range = frame->ordered_ranges[j];
            if (!((double)range < 0.0001)) {
                positive_range_sum += range;
                ++positive_count;
            }
        }
    }
    features->mean_three_nearest = mean_range(three_nearest_sum, three_nearest_count);
    features->positive_mean_range = positive_count != 0 ? mean_range(positive_range_sum, positive_count) : 0;

    float squared_deviations = 0;
    for (size_t i = 0; i < FP2_RADAR_FALL_WINDOW; ++i) {
        const Fp2RadarFallFrame *frame = &window->frames[i];
        for (size_t j = 0; j < frame->count; ++j) {
            const float range = frame->ordered_ranges[j];
            // The ARM's carry-set comparison includes unordered observations.
            if (!((double)range < 0.0001)) {
                const float deviation = range - features->positive_mean_range;
                squared_deviations += deviation * deviation;
            }
        }
    }
    features->positive_range_variance = positive_count != 0 ? mean_range(squared_deviations, positive_count) : 0;
}

Fp2RadarFallHeight fp2_radar_fall_window_push(Fp2RadarFallWindow *window,
                                             const Fp2RadarFallCalibration *calibration,
                                             const Fp2RadarFallPoint *points,
                                             size_t count, uint32_t original_count) {
    if (count == 0) {
        window->height = FP2_RADAR_FALL_WINDOW_INCOMPLETE;
        if (window->empty_frames < 20) {
            ++window->empty_frames;
        }
        if (window->empty_frames > 2) {
            window->frame_index = -1;
        }
        return FP2_RADAR_FALL_WINDOW_INCOMPLETE;
    }

    window->empty_frames = 0;
    if (window->frame_index < 10000) {
        ++window->frame_index;
    }
    size_t index = (size_t)window->frame_index;
    if (index >= FP2_RADAR_FALL_WINDOW) {
        index = FP2_RADAR_FALL_WINDOW - 1;
        memmove(window->frames, window->frames + 1, index * sizeof(*window->frames));
    }
    if (count > FP2_RADAR_FALL_POINTS) {
        count = FP2_RADAR_FALL_POINTS;
    }
    collect_frame(&window->frames[index], calibration, points, count, original_count);
    window->point_count = 0;
    window->original_count = 0;
    for (size_t i = 0; i <= index; ++i) {
        window->point_count += window->frames[i].count;
        window->original_count += window->frames[i].original_count;
    }
    if (index < FP2_RADAR_FALL_WINDOW - 1) {
        return FP2_RADAR_FALL_WINDOW_INCOMPLETE;
    }

    calculate_features(window);
    const uint16_t height_cm = calibration->bed_height_cm < 31 ? 31 : calibration->bed_height_cm;
    const float bed_height_m = (float)height_cm / 100.0f;
    float threshold = (float)((double)bed_height_m - 0.05);
    if ((double)threshold >= 0.6) {
        threshold = 0.6f;
    } else if ((double)threshold < 0.31) {
        threshold = 0.31f;
    }
    const float height = calibration->installation_height - window->features.mean_range;
    const float moving_height = calibration->installation_height - window->features.moving_mean_range;
    window->height = height <= threshold ? FP2_RADAR_FALL_AT_OR_BELOW_BED : FP2_RADAR_FALL_ABOVE_BED;
    window->moving_points_low = moving_height <= threshold + 0.1f;
    window->below_bed_margin = window->height == FP2_RADAR_FALL_AT_OR_BELOW_BED &&
                               !(height > threshold - 0.1f);
    return window->height;
}

static void reset_fall_decision_history(Fp2RadarFallDecision *decision, uint32_t sensitivity,
                                        uint16_t delay_seconds) {
    memset(decision->dsp_samples, 0, sizeof(decision->dsp_samples));
    decision->dsp_sample_count = 0;
    if (delay_seconds < 10) {
        delay_seconds = 10;
    } else if (delay_seconds > 60) {
        delay_seconds = 60;
    }
    decision->delay_seconds = delay_seconds;
    decision->delay_weight = (float)(80.0 / (10 * delay_seconds));
    decision->dsp_threshold = sensitivity == 1 ? 20.0f : sensitivity == 2 ? 10.0f : 5.0f;
    decision->dsp_credible = true;
    decision->check_dsp_background = true;
}

void fp2_radar_fall_decision_init(Fp2RadarFallDecision *decision, uint32_t sensitivity,
                                 uint16_t delay_seconds) {
    memset(decision, 0, sizeof(*decision));
    reset_fall_decision_history(decision, sensitivity, delay_seconds);
}

static float maximum_sample(const float *samples, size_t count) {
    float peak = samples[0];
    for (size_t i = 1; i < count; ++i) {
        if (samples[i] > peak) {
            peak = samples[i];
        }
    }
    return peak;
}

void fp2_radar_fall_dsp_sample(Fp2RadarFallDecision *decision, float score) {
    decision->raw_dsp_score = score;
    if (decision->dsp_sample_count == FP2_RADAR_FALL_DSP_HISTORY) {
        const size_t count = FP2_RADAR_FALL_DSP_HISTORY - 1;
        memmove(decision->dsp_samples, decision->dsp_samples + 1, count * sizeof(float));
        decision->dsp_samples[count] = score;
    } else {
        decision->dsp_samples[decision->dsp_sample_count++] = score;
    }
    if (decision->check_dsp_background && decision->dsp_sample_count >= 100) {
        decision->check_dsp_background = false;
        if (maximum_sample(decision->dsp_samples, 100) > 10.0f) {
            decision->dsp_credible = false;
        }
    }
    const float peak = maximum_sample(decision->dsp_samples, decision->dsp_sample_count);
    decision->peak_dsp_score = peak;
    decision->dsp_weight = peak > 0.0f ? (peak > 30.0f ? 30.0f : peak) : 0.0f;
}

static void update_fall_scores(Fp2RadarFallDecision *decision, const Fp2RadarFallWindow *window,
                               Fp2RadarFallHeight height) {
    const float point_weight = (float)((double)window->point_count / 100.0);
    const float variance = window->features.positive_range_variance;
    const bool stable = variance <= 0.15f;
    const bool low = height == FP2_RADAR_FALL_AT_OR_BELOW_BED;
    const bool above = height == FP2_RADAR_FALL_ABOVE_BED;
    const bool already_fallen = decision->status != FP2_RADAR_FALL_CLEAR;
    const bool moving_and_unstable = !window->moving_points_low && variance > 0.15f;
    const float suspect_weight = decision->delay_seconds < 20 ? 0.4f : decision->delay_weight;
    decision->point_weight = point_weight;

    if (stable && low) {
        decision->suspect_score += suspect_weight * point_weight;
    }
    if (!already_fallen && above) {
        decision->suspect_score -= 5.0f * suspect_weight;
    } else if (already_fallen && moving_and_unstable) {
        decision->suspect_score -= 5.0f * point_weight;
    }
    if (decision->suspect_score > 100.0f) {
        decision->suspect_score = 100.0f;
    } else if (!(decision->suspect_score > 0.0f)) {
        decision->suspect_score = 0.0f;
    }

    const float dsp_weight = decision->dsp_weight;
    if (dsp_weight <= 0.0f) {
        decision->dsp_triggered = false;
    }
    if (decision->status != FP2_RADAR_FALL_CONFIRMED && decision->raw_dsp_score > decision->dsp_threshold) {
        if (!decision->dsp_triggered && decision->dsp_credible) {
            decision->score = 0.0f;
            decision->dsp_triggered = true;
        }
        decision->last_dsp_weight = dsp_weight;
    }
    if (stable && (window->below_bed_margin || low)) {
        if (decision->dsp_credible) {
            const float weighted_points = (dsp_weight * point_weight) * decision->delay_weight;
            double increment = 0.08 * (double)weighted_points;
            if (!window->below_bed_margin) {
                increment *= 0.8;
            }
            decision->score = (float)((double)decision->score + increment);
        } else {
            const float increment = decision->delay_weight * point_weight;
            if (window->below_bed_margin) {
                decision->score += increment;
            } else {
                decision->score = (float)((double)decision->score + 0.8 * (double)increment);
            }
        }
    }
    if ((decision->status != FP2_RADAR_FALL_CONFIRMED && above) ||
        (already_fallen && moving_and_unstable)) {
        decision->score -= 5.0f * point_weight;
    }
    if ((double)decision->score <= 0.0001) {
        decision->score = 0.0f;
        decision->dsp_weight = 0.0f;
    } else if (decision->score > 100.0f) {
        decision->score = 100.0f;
    }
}

Fp2RadarFallStatus fp2_radar_fall_decide(Fp2RadarFallDecision *decision,
                                        const Fp2RadarFallWindow *window, Fp2RadarFallHeight height) {
    if (height != FP2_RADAR_FALL_WINDOW_INCOMPLETE) {
        update_fall_scores(decision, window, height);
    }
    if (decision->score > 80.0f) {
        decision->status = FP2_RADAR_FALL_CONFIRMED;
    }
    if (decision->status == FP2_RADAR_FALL_CLEAR && decision->suspect_score >= 80.0f &&
        height != FP2_RADAR_FALL_WINDOW_INCOMPLETE) {
        decision->status = FP2_RADAR_FALL_SUSPECTED;
    }
    if ((decision->status == FP2_RADAR_FALL_CONFIRMED && decision->score < 56.0f) ||
        (decision->status == FP2_RADAR_FALL_SUSPECTED && decision->suspect_score < 56.0f)) {
        decision->status = FP2_RADAR_FALL_CLEAR;
        decision->last_dsp_weight = 0.0f;
        decision->dsp_triggered = false;
        decision->dsp_sample_count = 0;
        decision->dsp_weight = 0.0f;
    }
    return decision->status;
}

void fp2_radar_fall_tracker_init(Fp2RadarFallTracker *tracker, float frame_seconds,
                                 const Fp2RadarFallFrameConfig *config) {
    memset(tracker, 0, sizeof(*tracker));
    tracker->next_id = 1;
    fp2_radar_motion_model(frame_seconds, &tracker->model, &tracker->initial_covariance);
    fp2_radar_fall_window_init(&tracker->window);
    fp2_radar_fall_decision_init(&tracker->decision, config->sensitivity, config->delay_seconds);
}

static void classify_fall_track(Fp2RadarFallTracker *tracker, const Fp2RadarFallFrameConfig *config,
                                size_t count, size_t assigned) {
    Fp2RadarFallPoint selected[FP2_RADAR_FALL_POINTS];
    const size_t used = fp2_radar_fall_select_points(selected, tracker->candidates, count, tracker->indices,
                                                      assigned, config->calibration.installation_height);
    const Fp2RadarFallHeight height = fp2_radar_fall_window_push(&tracker->window, &config->calibration,
                                                                 selected, used, (uint32_t)assigned);
    fp2_radar_fall_decide(&tracker->decision, &tracker->window, height);
}

static bool retain_fall_presence(Fp2RadarFallTracker *tracker, const Fp2RadarFallSignals *signals) {
    if (!signals->presence && signals->reported_alarm != FP2_RADAR_FALL_CLEAR &&
        ++tracker->retained_presence_frames < 600) {
        return true;
    }
    tracker->retained_presence_frames = 0;
    return signals->presence;
}

Fp2RadarFallReportResult fp2_radar_fall_process_frame(Fp2RadarFallTracker *tracker,
    const Fp2RadarFallFrameConfig *config, const Fp2RadarFallSignals *signals,
    const Fp2RadarFrameDescriptor *cloud, const Fp2RadarPoint *points) {
    const uint64_t raw_count = (uint64_t)cloud->dynamic_count + cloud->static_count;
    if (raw_count > FP2_RADAR_FRAME_POINTS || (raw_count != 0 && !points)) {
        return FP2_RADAR_FALL_REPORT_EMPTY;
    }
    const bool present = retain_fall_presence(tracker, signals);
    fp2_radar_fall_dsp_sample(&tracker->decision, signals->fall_score);
    if (signals->process_on == 0) {
        return FP2_RADAR_FALL_REPORT_EMPTY;
    }

    const size_t count = fp2_radar_fall_project_points(tracker->candidates, points, (size_t)raw_count,
                                                         cloud->dynamic_count, 0.6f);
    Fp2RadarFallFilter *track = &tracker->filter;
    if (tracker->active) {
        tracker->active = fp2_radar_fall_predict(&tracker->model, track);
    }
    Fp2RadarFallTrackGate gate = {.predicted_x = track->predicted[0], .predicted_y = track->predicted[1],
                                 .last_x = track->last[0], .last_y = track->last[1], .id = tracker->track_id};
    fp2_radar_fall_associate(tracker->assignments, tracker->candidates, count,
                            &gate, tracker->active, 1.0f, 1.2f);
    if (tracker->active) {
        const size_t assigned = fp2_radar_fall_update_track(&tracker->model, track, tracker->candidates,
            tracker->assignments, count, tracker->track_id, tracker->indices);
        fp2_radar_fall_confirm_track(&tracker->startup, track, signals->motion);
        classify_fall_track(tracker, config, count, assigned);
    } else {
        const size_t assigned = fp2_radar_fall_allocate_track(&tracker->initial_covariance, track,
            &tracker->startup, tracker->candidates, tracker->assignments, count, tracker->indices);
        if (assigned != 0) {
            tracker->active = true;
            tracker->track_id = tracker->next_id++;
            if (tracker->next_id == 0) {
                tracker->next_id = 1;
            }
            if (!tracker->output.classifier_initialized) {
                fp2_radar_fall_window_init(&tracker->window);
                reset_fall_decision_history(&tracker->decision, config->sensitivity, config->delay_seconds);
                classify_fall_track(tracker, config, count, assigned);
                tracker->decision.status = FP2_RADAR_FALL_CLEAR;
                tracker->output.classifier_initialized = true;
            }
        }
    }
    if (tracker->active && fp2_radar_fall_track_expired(&tracker->startup, track)) {
        tracker->active = false;
        if (tracker->decision.status == FP2_RADAR_FALL_CLEAR) {
            tracker->output.classifier_initialized = false;
        }
    }
    const Fp2RadarFallReportResult result = fp2_radar_fall_report(&tracker->output, &tracker->startup,
        tracker->active ? track : NULL, tracker->track_id, tracker->decision.status, present,
        config->mount, config->room_mask);
    if (result == FP2_RADAR_FALL_REPORT_RELEASE_TRACK) {
        tracker->active = false;
    }
    return result;
}
