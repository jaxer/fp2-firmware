#include "person_detection.h"

#include <math.h>
#include <string.h>

// The feature vector groups fixed ten-observation series after the
// aggregate extents and two centered histograms.
enum {
    X, Y, Z, RADIAL, AXES,
    HEIGHT_HISTOGRAM = 4,
    X_HISTOGRAM = 24,
    VOLUME = 44,
    RADIAL_LOW = 54,
    RADIAL_HIGH = 64,
    RADIAL_SPAN = 74,
    POINTS = 84,
    X_SPAN = 94,
    HEIGHT_SPAN = 104,
    XZ_AREA = 114,
    XY_AREA = 124,
    YZ_AREA = 134,
};

_Static_assert(sizeof(Fp2RadarPersonModel) == 43500, "Unexpected FP2 AI person model length");

void fp2_radar_person_reset(Fp2RadarPersonDetection *state) {
    *state = (Fp2RadarPersonDetection){.height_samples = -1, .decision = FP2_RADAR_PERSON_PENDING};
}

static unsigned centered_bin(float value, float mean) {
    const float relative = (value - mean) + 1.0f;
    const float bucket = ceilf(relative / 0.1f);
    if (!(bucket > 1.0f)) {
        return 0;
    }
    if (bucket >= FP2_RADAR_PERSON_BINS) {
        return FP2_RADAR_PERSON_BINS - 1;
    }
    return (unsigned)bucket - 1;
}

static Fp2RadarPersonObservation observe_cloud(const Fp2RadarPosturePoint *points,
                                               const float *radial_velocity, size_t count) {
    Fp2RadarPersonObservation frame = {
        .minimum = {points[0].x, points[0].y, points[0].height, radial_velocity[0]},
        .maximum = {points[0].x, points[0].y, points[0].height, radial_velocity[0]},
        .count = (uint8_t)count,
    };
    float sum_x = 0.0f;
    float sum_z = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        const float values[AXES] = {points[i].x, points[i].y, points[i].height, radial_velocity[i]};
        for (size_t axis = 0; axis < AXES; ++axis) {
            if (values[axis] < frame.minimum[axis]) {
                frame.minimum[axis] = values[axis];
            }
            if (frame.maximum[axis] < values[axis]) {
                frame.maximum[axis] = values[axis];
            }
        }
        sum_x = values[X] + sum_x;
        sum_z = values[Z] + sum_z;
    }
    if (count == 0) {
        frame.mean_height = NAN;
        return frame;
    }
    const float mean_x = sum_x / (float)count;
    frame.mean_height = sum_z / (float)count;
    for (size_t i = 0; i < count; ++i) {
        ++frame.x_bins[centered_bin(points[i].x, mean_x)];
        ++frame.height_bins[centered_bin(points[i].height, frame.mean_height)];
    }
    return frame;
}

static void build_features(const Fp2RadarPersonObservation history[FP2_RADAR_PERSON_WINDOW],
                           float features[FP2_RADAR_PERSON_FEATURES]) {
    memset(features, 0, FP2_RADAR_PERSON_FEATURES * sizeof(*features));
    float minimum[3] = {history[0].minimum[X], history[0].minimum[Y], history[0].minimum[Z]};
    float maximum[3] = {history[0].maximum[X], history[0].maximum[Y], history[0].maximum[Z]};
    for (size_t i = 0; i < FP2_RADAR_PERSON_WINDOW; ++i) {
        const Fp2RadarPersonObservation *frame = &history[i];
        for (size_t axis = X; axis <= Z; ++axis) {
            if (frame->minimum[axis] < minimum[axis]) {
                minimum[axis] = frame->minimum[axis];
            }
            if (maximum[axis] < frame->maximum[axis]) {
                maximum[axis] = frame->maximum[axis];
            }
        }
        for (size_t bin = 0; bin < FP2_RADAR_PERSON_BINS; ++bin) {
            features[HEIGHT_HISTOGRAM + bin] += frame->height_bins[bin];
            features[X_HISTOGRAM + bin] += frame->x_bins[bin];
        }
        const float x = frame->maximum[X] - frame->minimum[X];
        const float y = frame->maximum[Y] - frame->minimum[Y];
        const float z = frame->maximum[Z] - frame->minimum[Z];
        features[VOLUME + i] = z * (y * x);
        features[RADIAL_LOW + i] = frame->minimum[RADIAL];
        features[RADIAL_HIGH + i] = frame->maximum[RADIAL];
        features[RADIAL_SPAN + i] = frame->maximum[RADIAL] - frame->minimum[RADIAL];
        features[POINTS + i] = frame->count;
        features[X_SPAN + i] = x;
        features[HEIGHT_SPAN + i] = z;
        features[XY_AREA + i] = y * x;
        features[XZ_AREA + i] = z * x;
        features[YZ_AREA + i] = z * y;
    }
    features[1] = maximum[X] - minimum[X];
    features[2] = maximum[Y] - minimum[Y];
    features[3] = maximum[Z] - minimum[Z];
    features[0] = features[3] * (features[2] * features[1]);
}

static float height_extent(const Fp2RadarPersonObservation history[FP2_RADAR_PERSON_WINDOW]) {
    float low = history[0].minimum[Z];
    float high = history[0].maximum[Z];
    for (size_t i = 1; i < FP2_RADAR_PERSON_WINDOW; ++i) {
        if (history[i].minimum[Z] < low) {
            low = history[i].minimum[Z];
        }
        if (high < history[i].maximum[Z]) {
            high = history[i].maximum[Z];
        }
    }
    return high - low;
}

static bool push_observation(Fp2RadarPersonDetection *state, const Fp2RadarPosturePoint *points,
                             const float *radial_velocity, size_t count, float features[FP2_RADAR_PERSON_FEATURES]) {
    if (state->observations < FP2_RADAR_PERSON_WINDOW) {
        ++state->observations;
    } else {
        memmove(state->history, state->history + 1, (FP2_RADAR_PERSON_WINDOW - 1) * sizeof(*state->history));
    }
    state->history[state->observations - 1] = observe_cloud(points, radial_velocity, count);
    if (state->observations < FP2_RADAR_PERSON_WINDOW) {
        return false;
    }

    if (features) {
        build_features(state->history, features);
    }
    if (state->height_samples < 100) {
        ++state->height_samples;
    }
    size_t index = state->height_samples;
    if (index >= FP2_RADAR_PERSON_WINDOW) {
        index = FP2_RADAR_PERSON_WINDOW - 1;
        memmove(state->height_widths, state->height_widths + 1, index * sizeof(*state->height_widths));
    }
    state->height_widths[index] = features ? features[3] : height_extent(state->history);
    return true;
}

bool fp2_radar_person_observe(Fp2RadarPersonDetection *state, const Fp2RadarPosturePoint *points,
                             const float *radial_velocity, size_t count,
                             float features[FP2_RADAR_PERSON_FEATURES]) {
    return count != 0 && count <= FP2_RADAR_POSTURE_POINTS &&
           push_observation(state, points, radial_velocity, count, features);
}

float fp2_radar_person_score(const Fp2RadarPersonModel *model, const float features[FP2_RADAR_PERSON_FEATURES]) {
    float scaled[FP2_RADAR_PERSON_FEATURES];
    float linear = 0.0f;
    float diagonal = 0.0f;
    float pairs = 0.0f;
    for (size_t i = 0; i < FP2_RADAR_PERSON_FEATURES; ++i) {
        float value = features[i] - model->mean[i];
        if (model->deviation[i] != 0.0f) {
            value /= model->deviation[i];
        }
        scaled[i] = model->scale * value;
        linear += scaled[i] * model->linear[i];
        diagonal += model->diagonal[i] * (scaled[i] * scaled[i]);
    }
    size_t coefficient = 0;
    for (size_t i = 0; i < FP2_RADAR_PERSON_FEATURES; ++i) {
        for (size_t j = i + 1; j < FP2_RADAR_PERSON_FEATURES; ++j) {
            pairs += model->pairs[coefficient++] * (scaled[i] * scaled[j]);
        }
    }
    return model->offset + (pairs + (diagonal + (linear + model->bias)));
}

int fp2_radar_person_classify(Fp2RadarPersonDetection *state, const Fp2RadarPersonModel *model,
                             const Fp2RadarPosturePoint *points, const float *radial_velocity, size_t count) {
    if (state->decision != FP2_RADAR_PERSON_PENDING) {
        return state->decision;
    }
    float features[FP2_RADAR_PERSON_FEATURES];
    if (fp2_radar_person_observe(state, points, radial_velocity, count, features)) {
        state->decision = fp2_radar_person_score(model, features) < 0.0f;
    }
    return state->decision;
}

static void swap_points(Fp2RadarPosturePoint *points, float *radial_velocity, size_t a, size_t b) {
    const Fp2RadarPosturePoint point = points[a];
    const float radial = radial_velocity[a];
    points[a] = points[b];
    points[b] = point;
    radial_velocity[a] = radial_velocity[b];
    radial_velocity[b] = radial;
}

size_t fp2_radar_person_filter_height(const Fp2RadarPersonDetection *state, Fp2RadarPosturePoint *points,
                                     float *radial_velocity, size_t count) {
    if (state->height_samples <= FP2_RADAR_PERSON_WINDOW || count > FP2_RADAR_POSTURE_POINTS) {
        return count;
    }
    float widths[FP2_RADAR_PERSON_WINDOW];
    memcpy(widths, state->height_widths, sizeof(widths));
    float height = 0.0f;
    for (size_t i = 0; i < FP2_RADAR_PERSON_WINDOW; ++i) {
        height = state->history[i].mean_height + height;
        for (size_t j = i; j > 0 && widths[j] < widths[j - 1]; --j) {
            const float width = widths[j];
            widths[j] = widths[j - 1];
            widths[j - 1] = width;
        }
    }
    height /= FP2_RADAR_PERSON_WINDOW;
    const float median = (widths[4] + widths[5]) * 0.5f;
    const double radius = 0.7 * (double)(median < 0.5f ? 0.5f : median);
    const float low = (float)((double)height - radius);
    const float high = (float)((double)height + radius);

    uint8_t rejected[FP2_RADAR_POSTURE_POINTS] = {0};
    uint8_t kept[FP2_RADAR_POSTURE_POINTS];
    size_t rejects = 0;
    size_t accepts = 0;
    for (size_t i = 0; i < count; ++i) {
        if (points[i].height < low || points[i].height > high) {
            rejected[rejects++] = (uint8_t)i;
        } else {
            kept[accepts++] = (uint8_t)i;
        }
    }
    if (rejects == 0) {
        return accepts;
    }
    // The native pass walks all accepted indices in reverse, with zero
    // padding after its rejected list. That padding affects point order.
    size_t left = 0;
    for (size_t right = accepts; right > 0;) {
        const uint8_t end = kept[--right];
        if (rejected[left] < end) {
            swap_points(points, radial_velocity, rejected[left++], end);
        }
    }
    return accepts;
}

static float squared_distance(Fp2RadarPersonCenter a, Fp2RadarPersonCenter b) {
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    return dy * dy + dx * dx;
}

static size_t filter_horizontal(Fp2RadarPosturePoint *points, float *radial_velocity, size_t count,
                                Fp2RadarPersonCenter center) {
    uint8_t rejected[FP2_RADAR_POSTURE_POINTS];
    uint8_t kept[FP2_RADAR_POSTURE_POINTS];
    size_t rejects = 0;
    size_t accepts = 0;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarPersonCenter position = {points[i].x, points[i].y};
        if ((double)squared_distance(position, center) > 0.36) {
            rejected[rejects++] = (uint8_t)i;
        } else {
            kept[accepts++] = (uint8_t)i;
        }
    }
    // The rejected indices are updated in place after each swap, so the
    // resulting prefix can still contain a rejected point.
    for (size_t i = 0; i < accepts; ++i) {
        for (size_t j = 0; j < rejects; ++j) {
            if (rejected[j] < kept[i]) {
                swap_points(points, radial_velocity, rejected[j], kept[i]);
                rejected[j] = kept[i];
                break;
            }
        }
    }
    return accepts;
}

static void reset_vote(Fp2RadarPersonTrack *track, uint8_t votes, bool armed, uint8_t zone) {
    // The vote counter also arms a phase. Zero permits a new vote without
    // discarding the rolling cloud.
    track->votes = votes;
    track->positive_votes = 0;
    track->armed = armed;
    track->reference_armed = armed;
    track->vote_zone = zone;
    track->moving_frames = 0;
}

void fp2_radar_person_track_reset(Fp2RadarPersonTrack *track, bool enabled, bool reused_nonperson) {
    *track = (Fp2RadarPersonTrack){
        .subtype = enabled && !reused_nonperson ? FP2_RADAR_PERSON_UNKNOWN : FP2_RADAR_PERSON_OTHER,
        .reported_subtype = enabled && !reused_nonperson ? FP2_RADAR_PERSON_UNKNOWN : FP2_RADAR_PERSON_OTHER,
        .previous_subtype = FP2_RADAR_PERSON_UNKNOWN,
        .initialized = enabled,
        .reused_nonperson = enabled && reused_nonperson,
        .isolated = true,
        .group_subtype = FP2_RADAR_PERSON_UNKNOWN,
    };
    fp2_radar_person_reset(&track->detection);
}

static void update_centers(Fp2RadarPersonTrack *track, Fp2RadarPersonCenter center) {
    const size_t window = FP2_RADAR_PERSON_CENTER_WINDOW;
    if (track->center_count < window) {
        track->recent_centers[track->center_count++] = center;
    } else {
        memmove(track->recent_centers, track->recent_centers + 1, (window - 1) * sizeof(center));
        track->recent_centers[window - 1] = center;
    }
}

static Fp2RadarPersonCenter smooth_center(Fp2RadarPersonTrack *track, bool near_peer) {
    const size_t newest = track->center_count - 1;
    if (near_peer) {
        track->recent_centers[newest] = track->recent_centers[newest - 1];
        return track->recent_centers[newest];
    }
    Fp2RadarPersonCenter center = {0};
    for (size_t i = 0; i < track->center_count; ++i) {
        center.x = track->recent_centers[i].x + center.x;
        center.y = track->recent_centers[i].y + center.y;
    }
    center.x /= track->center_count;
    center.y /= track->center_count;
    track->recent_centers[newest] = center;
    return center;
}

static size_t neighbor_index(const Fp2RadarPersonTrack *track, uint8_t slot) {
    size_t i = 0;
    while (i < track->neighbor_count && track->neighbors[i].slot != slot) {
        ++i;
    }
    return i;
}

static void remove_neighbor(Fp2RadarPersonTrack *track, size_t index) {
    --track->neighbor_count;
    memmove(track->neighbors + index, track->neighbors + index + 1,
            (track->neighbor_count - index) * sizeof(*track->neighbors));
}

static const Fp2RadarPersonSlot *find_slot(const Fp2RadarPersonSlot *active, size_t count, uint8_t slot) {
    for (size_t i = 0; i < count; ++i) {
        if (active[i].slot == slot) {
            return &active[i];
        }
    }
    return NULL;
}

static bool near_another_slot(const Fp2RadarPersonSlot *active, size_t count, size_t self) {
    const Fp2RadarPersonCenter center = active[self].frame->center;
    for (size_t i = 0; i < count; ++i) {
        if (i != self && squared_distance(active[i].frame->center, center) < 2.25f) {
            return true;
        }
    }
    return false;
}

static void find_neighbors(const Fp2RadarPersonSlot *active, size_t count, size_t self) {
    Fp2RadarPersonTrack *track = active[self].track;
    const Fp2RadarPersonCenter center = active[self].frame->center;
    const bool was_isolated = track->isolated;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarPersonSlot *neighbor = &active[i];
        Fp2RadarPersonTrack *peer = neighbor->track;
        if (i == self || peer->subtype == FP2_RADAR_PERSON_STATIONARY ||
            !(neighbor->frame->confirmed || neighbor->frame->counted) ||
            !(squared_distance(neighbor->frame->center, center) < 1.0f)) {
            continue;
        }
        if (was_isolated) {
            if (track->subtype >= 0) {
                track->group_subtype = track->subtype;
            }
            track->isolated = false;
            peer->splitting = false;
        }
        if (track->neighbor_count < FP2_RADAR_PERSON_PEERS &&
            neighbor_index(track, neighbor->slot) == track->neighbor_count) {
            int8_t subtype = peer->subtype;
            if (subtype == FP2_RADAR_PERSON_UNKNOWN && peer->group_subtype == FP2_RADAR_PERSON_OTHER) {
                subtype = FP2_RADAR_PERSON_OTHER;
            }
            track->neighbors[track->neighbor_count++] = (Fp2RadarPersonNeighbor){neighbor->slot, subtype};
            peer->splitting = false;
            if (was_isolated) {
                track->traveled_after_split = false;
            }
        }
    }
    if (was_isolated) {
        return;
    }
    for (size_t i = 0; i < track->neighbor_count;) {
        const Fp2RadarPersonNeighbor neighbor = track->neighbors[i];
        const Fp2RadarPersonSlot *peer = find_slot(active, count, neighbor.slot);
        if (peer && squared_distance(peer->frame->center, center) > 1.0f) {
            track->separated[track->separated_count++] = neighbor;
            track->pending_separation = true;
            peer->track->splitting = false;
            remove_neighbor(track, i);
        } else {
            ++i;
        }
    }
    if (track->neighbor_count != 0) {
        track->separated_count = 0;
        track->pending_separation = false;
    } else if (track->separated_count != 0) {
        track->isolated = true;
    }
}

static void reset_grouped_vote(Fp2RadarPersonTrack *track, uint8_t zone) {
    track->waiting_for_zone = false;
    track->rechecking = false;
    track->splitting = false;
    track->pending_separation = false;
    track->separated_count = 0;
    track->repeated_votes = 0;
    track->trajectory_count = 0;
    track->split_center = (Fp2RadarPersonCenter){0};
    track->detection.height_samples = 0;
    memset(track->detection.height_widths, 0, sizeof(track->detection.height_widths));
    for (size_t i = 0; i < FP2_RADAR_PERSON_WINDOW; ++i) {
        track->detection.history[i].mean_height = 0.0f;
    }
    reset_vote(track, 0, false, zone);
}

static void begin_split_vote(Fp2RadarPersonTrack *track, const Fp2RadarPersonFrame *frame, bool same_subtypes) {
    track->trajectory_count = 0;
    track->splitting = !same_subtypes;
    if (same_subtypes) {
        track->split_center = (Fp2RadarPersonCenter){0};
        reset_vote(track, 2, true, frame->zone);
    } else {
        track->split_center = frame->center;
        track->subtype = FP2_RADAR_PERSON_OTHER;
        track->waiting_for_zone = false;
        reset_vote(track, 0, false, frame->zone);
    }
}

static bool rearm_separated_slots(const Fp2RadarPersonSlot *active, size_t count, size_t self) {
    Fp2RadarPersonTrack *track = active[self].track;
    bool same_subtypes = true;
    for (size_t i = 0; i < track->separated_count; ++i) {
        same_subtypes = same_subtypes && track->separated[i].subtype == track->group_subtype;
    }
    for (size_t i = 0; i < track->separated_count; ++i) {
        const Fp2RadarPersonSlot *peer = find_slot(active, count, track->separated[i].slot);
        if (peer) {
            begin_split_vote(peer->track, peer->frame, same_subtypes);
            if (!same_subtypes) {
                peer->track->pending_separation = false;
            }
        }
    }
    begin_split_vote(track, active[self].frame, same_subtypes);
    track->pending_separation = false;
    if (same_subtypes) {
        track->separated_count = 0;
    }
    return same_subtypes;
}

static void record_trajectory(Fp2RadarPersonTrack *track, Fp2RadarPersonCenter center) {
    if (track->trajectory_count < FP2_RADAR_PERSON_TRAJECTORY) {
        ++track->trajectory_count;
    } else {
        memmove(track->trajectory, track->trajectory + 1,
                (FP2_RADAR_PERSON_TRAJECTORY - 1) * sizeof(center));
    }
    track->trajectory[track->trajectory_count - 1] = center;
}

static void complete_split_vote(Fp2RadarPersonTrack *track, uint8_t zone) {
    if (track->votes != track->positive_votes && track->votes != 0) {
        track->subtype = FP2_RADAR_PERSON_OTHER;
        track->previous_subtype = track->subtype;
        track->waiting_for_zone = true;
        track->splitting = false;
        reset_vote(track, 21, true, zone);
    }
    bool traveled = false;
    for (size_t i = 0; i < track->trajectory_count; ++i) {
        traveled = traveled || squared_distance(track->trajectory[i], track->split_center) >= 2.0f;
        if (!traveled && track->votes != 0) {
            reset_vote(track, 0, false, zone);
        }
    }
    if (traveled && !track->traveled_after_split) {
        if (track->votes == track->positive_votes || track->votes == 0 || track->positive_votes != 0) {
            track->traveled_after_split = true;
            reset_vote(track, 0, false, zone);
        } else {
            track->waiting_for_zone = true;
            track->splitting = false;
            track->subtype = FP2_RADAR_PERSON_OTHER;
            reset_vote(track, 21, true, zone);
        }
        track->separated_count = 0;
        track->trajectory_count = 0;
        track->split_center = (Fp2RadarPersonCenter){0};
    }
    if (track->traveled_after_split && track->votes != 0) {
        const bool person = track->votes == track->positive_votes;
        track->subtype = person ? FP2_RADAR_PERSON_MOVING : FP2_RADAR_PERSON_OTHER;
        track->previous_subtype = track->subtype;
        track->waiting_for_zone = track->waiting_for_zone || !person;
        track->splitting = false;
        track->armed = true;
        track->moving_frames = 0;
        track->traveled_after_split = false;
    }
}

void fp2_radar_person_track_retire(const Fp2RadarPersonSlot *active, size_t active_count, size_t index) {
    const Fp2RadarPersonSlot *removed = &active[index];
    for (size_t i = 0; i < active_count; ++i) {
        Fp2RadarPersonTrack *peer = active[i].track;
        const size_t member = neighbor_index(peer, removed->slot);
        if (member == peer->neighbor_count) {
            continue;
        }
        remove_neighbor(peer, member);
        if (removed->track->neighbor_count == 0) {
            removed->track->isolated = true;
            reset_vote(removed->track, 21, true, removed->frame->zone);
        }
    }
}

size_t fp2_radar_person_track_update(const Fp2RadarPersonSlot *active, size_t active_count, size_t index,
                                     const Fp2RadarPersonModel *model, Fp2RadarPosturePoint *points,
                                     float *radial_velocity, size_t count) {
    Fp2RadarPersonTrack *track = active[index].track;
    Fp2RadarPersonFrame *frame = active[index].frame;
    if (!frame->enabled) {
        if ((double)squared_distance(frame->center, frame->origin) > 0.25) {
            track->subtype = FP2_RADAR_PERSON_OTHER;
        }
        return count;
    }
    if (!frame->confirmed || !frame->counted || count > FP2_RADAR_POSTURE_POINTS) {
        return count;
    }
    if (count == 0) {
        ++track->missed_support;
        return 0;
    }
    track->missed_support = 0;
    if (frame->previous_pose == 1) {
        count = filter_horizontal(points, radial_velocity, count, frame->center);
    }
    if (!track->initialized) {
        track->initialized = true;
        track->subtype = FP2_RADAR_PERSON_OTHER;
        track->previous_subtype = FP2_RADAR_PERSON_OTHER;
        reset_vote(track, 2, true, frame->zone);
    }
    if (track->reused_nonperson) {
        track->reused_nonperson = false;
        if (track->subtype == FP2_RADAR_PERSON_OTHER) {
            track->detection.decision = FP2_RADAR_PERSON_OTHER;
            reset_vote(track, 2, true, frame->zone);
        }
    }

    update_centers(track, frame->center);
    if (track->center_count < FP2_RADAR_PERSON_CENTER_WINDOW) {
        push_observation(&track->detection, points, radial_velocity, count, NULL);
        return count;
    }
    if (track->subtype == FP2_RADAR_PERSON_MOVING) {
        count = fp2_radar_person_filter_height(&track->detection, points, radial_velocity, count);
    }
    const Fp2RadarPersonCenter oldest = track->recent_centers[0];
    track->moving = (double)squared_distance(oldest, frame->center) >= 0.01;
    track->moving_frames = track->moving ? track->moving_frames + 1 : 0;
    if (track->subtype == FP2_RADAR_PERSON_STATIONARY) {
        frame->center = smooth_center(track, near_another_slot(active, active_count, index));
        if (track->moving_frames < 6 || (double)squared_distance(oldest, frame->center) < 0.16) {
            push_observation(&track->detection, points, radial_velocity, count, NULL);
            return count;
        }
        track->subtype = FP2_RADAR_PERSON_MOVING;
    } else {
        find_neighbors(active, active_count, index);
    }
    if (track->separated_count == 0) {
        track->pending_separation = false;
    }
    if (!track->isolated) {
        reset_grouped_vote(track, frame->zone);
        push_observation(&track->detection, points, radial_velocity, count, NULL);
        track->group_subtype = track->subtype;
        track->previous_subtype = track->subtype;
        track->traveled_after_split = false;
        return count;
    }
    if (track->splitting) {
        track->waiting_for_zone = false;
    }
    if (track->waiting_for_zone) {
        if (track->subtype == FP2_RADAR_PERSON_OTHER || track->vote_zone == frame->zone ||
            frame->zone_has_one_track) {
            push_observation(&track->detection, points, radial_velocity, count, NULL);
            return count;
        }
        track->vote_zone = frame->zone;
        track->repeated_votes = 0;
        track->waiting_for_zone = false;
    }
    if (track->pending_separation && !track->splitting && rearm_separated_slots(active, active_count, index)) {
        push_observation(&track->detection, points, radial_velocity, count, NULL);
        return count;
    }
    if (track->subtype > FP2_RADAR_PERSON_OTHER && track->armed && !track->splitting) {
        if (track->moving_frames < 5) {
            if (track->moving) {
                record_trajectory(track, frame->center);
            }
            push_observation(&track->detection, points, radial_velocity, count, NULL);
            return count;
        }
        track->rechecking = true;
        reset_vote(track, 0, false, frame->zone);
        track->trajectory_count = 0;
    }
    if ((track->subtype == FP2_RADAR_PERSON_OTHER && track->armed && !track->splitting) || !track->moving) {
        // The native observer still reads the first staged point for extrema
        // when a filter removes every point. The means on that frame are NaN.
        push_observation(&track->detection, points, radial_velocity, count, NULL);
        return count;
    }
    record_trajectory(track, frame->center);
    if (track->votes == 0) {
        float features[FP2_RADAR_PERSON_FEATURES];
        if (count == 0 || !push_observation(&track->detection, points, radial_velocity, count, features)) {
            return count;
        }
        track->detection.decision = fp2_radar_person_score(model, features) < 0.0f;
        track->votes = 1;
        track->positive_votes = (uint8_t)track->detection.decision;
    }
    if (track->splitting) {
        complete_split_vote(track, frame->zone);
        return count;
    }
    const int8_t vote = track->detection.decision;
    if (!track->rechecking) {
        track->subtype = vote;
    }
    if (track->votes == 1) {
        if (track->rechecking && track->subtype == track->previous_subtype &&
            track->previous_subtype != FP2_RADAR_PERSON_UNKNOWN) {
            ++track->repeated_votes;
        } else {
            track->repeated_votes = 1;
        }
        if (track->repeated_votes >= 5) {
            track->repeated_votes = 10;
            track->waiting_for_zone = true;
        }
        track->votes = 2;
        track->armed = true;
        track->reference_armed = true;
        track->rechecking = false;
        track->subtype = vote;
        track->previous_subtype = vote;
        track->vote_zone = frame->zone;
    }
    return count;
}
