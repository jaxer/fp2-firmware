#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "posture.h"
#include "radar.h"

enum { FEATURE_COUNT = 106 };

#include "posture_model.inc"

void fp2_radar_posture_reset(Fp2RadarPosture *state, uint8_t inherited_pose) {
    *state = (Fp2RadarPosture){.frames = -1, .class = 1, .pose = inherited_pose, .event_threshold = 3};
}

static float distance_squared(float ax, float ay, float bx, float by) {
    const float dx = ax - bx;
    const float dy = ay - by;
    return dy * dy + dx * dx;
}

static bool observe(const Fp2RadarPosturePoint *points, size_t count, Fp2RadarPostureObservation *observation) {
    if (count == 0 || count > FP2_RADAR_POSTURE_POINTS) {
        return false;
    }
    float heights[FP2_RADAR_POSTURE_POINTS];
    float x = 0.0f;
    float y = 0.0f;
    float velocity[3] = {0};
    for (size_t i = 0; i < count; ++i) {
        heights[i] = points[i].height;
        x = points[i].x + x;
        y = points[i].y + y;
        for (size_t axis = 0; axis < 3; ++axis) {
            velocity[axis] = points[i].velocity[axis] + velocity[axis];
        }
    }

    // Sort before summing: the model was fitted with this reduction order.
    for (size_t i = 0; i < count - 1; ++i) {
        for (size_t j = i + 1; j < count; ++j) {
            if (heights[i] < heights[j]) {
                const float height = heights[i];
                heights[i] = heights[j];
                heights[j] = height;
            }
        }
    }
    float sum = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        sum = heights[i] + sum;
    }
    const float mean = sum / (float)count;
    float variance = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        const float delta = heights[i] - mean;
        variance += delta * delta;
    }
    const float width = count == 1 ? 0.0f : 3.0f * sqrtf(variance / (float)(count - 1));
    float top = 0.0f;
    unsigned accepted = 0;
    for (size_t i = 0; i < count && accepted < 3; ++i) {
        if (heights[i] <= mean + width && heights[i] >= mean - width) {
            top = heights[i] + top;
            ++accepted;
        }
    }
    if (accepted == 0) {
        return false;
    }
    *observation = (Fp2RadarPostureObservation){
        .height = top / (float)accepted,
        .x = x / (float)count,
        .y = y / (float)count,
        .velocity = {velocity[0] / (float)count, velocity[1] / (float)count, velocity[2] / (float)count},
    };
    return true;
}

static float displacement(const Fp2RadarPostureObservation *observations, size_t index, size_t count) {
    const Fp2RadarPostureObservation *current = &observations[index];
    float maximum = 0.0f;
    for (size_t i = 1; i <= count; ++i) {
        const Fp2RadarPostureObservation *previous = &observations[index - i];
        const float distance = distance_squared(current->x, current->y, previous->x, previous->y);
        if (maximum < distance) {
            maximum = distance;
        }
    }
    return maximum;
}

static void clear_events(Fp2RadarPosture *state) {
    memset(state->events, 0, sizeof(state->events));
}

static bool append_observation(Fp2RadarPosture *state, const Fp2RadarPostureObservation *observation, uint8_t moving_points) {
    const uint8_t usable = state->recent_support <= 8 || moving_points <= 8;
    state->recent_support = moving_points;
    if (state->frames < 10000) {
        ++state->frames;
    }
    if (state->frames >= FP2_RADAR_POSTURE_FRAMES) {
        memmove(state->observations, state->observations + 1,
                (FP2_RADAR_POSTURE_FRAMES - 1) * sizeof(*state->observations));
        memmove(state->usable, state->usable + 1, FP2_RADAR_POSTURE_FRAMES - 1);
    }
    const size_t index = state->frames < FP2_RADAR_POSTURE_FRAMES ? (size_t)state->frames : FP2_RADAR_POSTURE_FRAMES - 1;
    state->observations[index] = *observation;
    state->usable[index] = usable;

    if (state->frames > 10 && state->frames < FP2_RADAR_POSTURE_FRAMES) {
        state->displacement = displacement(state->observations, index - 1, index - 1);
        if (state->class == 1 && !state->immobile && state->displacement < 0.25f) {
            clear_events(state);
            state->immobile = true;
            state->event_threshold = 3;
        }
        state->previous_displacement = state->displacement;
    }
    if (state->frames < FP2_RADAR_POSTURE_FRAMES - 1) {
        return false;
    }

    state->displacement = displacement(state->observations, FP2_RADAR_POSTURE_FRAMES - 1, FP2_RADAR_POSTURE_FRAMES - 1);
    if (state->class == 1 && !state->immobile) {
        if (state->displacement >= 0.25f) {
            state->event_threshold = 3;
        } else {
            for (size_t i = FP2_RADAR_POSTURE_FRAMES - 5; i < FP2_RADAR_POSTURE_FRAMES; ++i) {
                if (state->usable[i] == 1) {
                    clear_events(state);
                    state->immobile = true;
                    state->event_threshold = 3;
                    break;
                }
            }
        }
    }
    if (state->immobile && state->displacement > 0.5f && state->previous_displacement > 0.5f) {
        state->immobile = false;
        state->event_threshold = 3;
    }
    state->previous_displacement = state->displacement;
    return true;
}

static void build_features(const Fp2RadarPostureObservation *observations, float features[FEATURE_COUNT]) {
    const Fp2RadarPostureObservation *oldest = &observations[0];
    for (size_t i = 0; i < 20; ++i) {
        const Fp2RadarPostureObservation *later = &observations[i + 5];
        features[i] = sqrtf(distance_squared(oldest->x, oldest->y, later->x, later->y));
        features[i + 20] = oldest->height - later->height;
    }
    for (size_t start = 0; start < 21; ++start) {
        float sum[3] = {0};
        for (size_t i = start; i < start + 5; ++i) {
            for (size_t axis = 0; axis < 3; ++axis) {
                sum[axis] = observations[i].velocity[axis] + sum[axis];
            }
        }
        for (size_t axis = 0; axis < 3; ++axis) {
            features[40 + 3 * start + axis] = sum[axis] / 5.0f;
        }
    }

    float early = 0.0f;
    float middle = 0.0f;
    float late = 0.0f;
    for (size_t i = 0; i < 10; ++i) {
        early = observations[i].height + early;
        late = observations[i + 15].height + late;
    }
    for (size_t i = 5; i < 20; ++i) {
        middle = observations[i].height + middle;
    }
    early /= 10.0f;
    middle /= 15.0f;
    late /= 10.0f;
    features[103] = early - middle;
    features[104] = middle - late;
    features[105] = early - late;
}

static bool positive_score(const float features[FEATURE_COUNT], const float *weights, float bias) {
    float sum = 0.0f;
    for (size_t i = 0; i < FEATURE_COUNT; ++i) {
        sum += features[i] * weights[i];
    }
    return 0.0f < bias + sum;
}

static void append_event(Fp2RadarPosture *state, bool event) {
    memmove(state->events, state->events + 1, FP2_RADAR_POSTURE_FRAMES - 1);
    state->events[FP2_RADAR_POSTURE_FRAMES - 1] = event;
}

static void normalize_support(Fp2RadarPosture *state) {
    size_t previous = FP2_RADAR_POSTURE_FRAMES;
    for (size_t i = 0; i < FP2_RADAR_POSTURE_FRAMES; ++i) {
        if (state->usable[i] == 0) {
            if (previous != FP2_RADAR_POSTURE_FRAMES && i - previous >= 2 && i - previous < 4) {
                for (size_t gap = previous + 1; gap + 1 < i; ++gap) {
                    state->usable[gap] = 0;
                }
            }
            previous = i;
        }
    }
    size_t usable[FP2_RADAR_POSTURE_FRAMES];
    size_t count = 0;
    for (size_t i = 0; i < FP2_RADAR_POSTURE_FRAMES; ++i) {
        if (state->usable[i] == 1) {
            usable[count++] = i;
        }
    }
    for (size_t i = 2; i < count; ++i) {
        const size_t gap = usable[i - 1] - usable[i - 2];
        if (gap >= 2 && gap < 7 && usable[i] - usable[i - 1] == 1) {
            for (size_t j = usable[i - 2] + 1; j + 1 < usable[i - 1]; ++j) {
                state->usable[j] = 1;
                state->events[j] = 0;
            }
        }
    }
}

static size_t normalize_events(Fp2RadarPosture *state) {
    size_t previous = FP2_RADAR_POSTURE_FRAMES;
    for (size_t i = 0; i < FP2_RADAR_POSTURE_FRAMES; ++i) {
        if (state->events[i] == 1) {
            if (previous != FP2_RADAR_POSTURE_FRAMES && i - previous > 2) {
                memset(state->events, 0, previous + 1);
            }
            previous = i;
        }
    }
    size_t count = 0;
    for (size_t i = 0; i < FP2_RADAR_POSTURE_FRAMES; ++i) {
        count += state->events[i] == 1;
    }
    return count;
}

static bool recovery_displacement(Fp2RadarPosture *state, const Fp2RadarPostureObservation *current) {
    if (state->recovery_count == 5) {
        memmove(state->recovery_displacements, state->recovery_displacements + 1,
                4 * sizeof(*state->recovery_displacements));
    } else {
        ++state->recovery_count;
    }
    state->recovery_displacements[state->recovery_count - 1] =
        distance_squared(current->x, current->y, state->class_x, state->class_y);
    size_t exceeded[5];
    size_t count = 0;
    for (size_t i = 0; i < state->recovery_count; ++i) {
        if ((double)state->recovery_displacements[i] > 0.45) {
            exceeded[count++] = i;
        }
    }
    return count >= 3 && exceeded[count - 1] - exceeded[count - 3] == 2;
}

static uint8_t classify(Fp2RadarPosture *state) {
    if (state->class_frames < 65530) {
        ++state->class_frames;
    }
    normalize_support(state);
    bool continuous_support = state->usable[FP2_RADAR_POSTURE_FRAMES - 1] == 1;
    for (size_t i = FP2_RADAR_POSTURE_FRAMES - 10; i < FP2_RADAR_POSTURE_FRAMES; ++i) {
        continuous_support &= state->usable[i] != 0;
    }
    const Fp2RadarPostureObservation *current = &state->observations[FP2_RADAR_POSTURE_FRAMES - 1];
    bool transition = false;
    if (continuous_support) {
        state->immobile = false;
        state->event_threshold = 3;
        if (state->class_frames < 65530 && state->unsupported_frames < 65530) {
            ++state->unsupported_frames;
        }
        transition = state->class == 1 && state->class_frames >= 2100 &&
                     (double)state->unsupported_frames / state->class_frames >= 0.9;
    } else {
        state->class_frames = 1;
        state->unsupported_frames = 0;
        if (state->class == 2 && state->immobile_warmup < 8) {
            ++state->immobile_warmup;
            return 2;
        }
    }
    bool event = false;
    if (!continuous_support) {
        float features[FEATURE_COUNT];
        build_features(state->observations, features);
        if (state->class == 1) {
            event = positive_score(features, posture_model + 3, posture_model[0]);
        } else {
            event = positive_score(features, posture_model + 3 + FEATURE_COUNT, posture_model[1]) &&
                    positive_score(features, posture_model + 3 + 2 * FEATURE_COUNT, posture_model[2]);
        }
    }
    if (!transition) {
        if (displacement(state->observations, FP2_RADAR_POSTURE_FRAMES - 1, 5) > 0.25f) {
            event = state->class == 2;
        }
        append_event(state, event);
        const size_t count = normalize_events(state);
        transition = state->class == 1 && count >= state->event_threshold;
        if (state->class == 2 && (recovery_displacement(state, current) || count >= 5)) {
            state->class = 1;
            clear_events(state);
            memset(state->recovery_displacements, 0, sizeof(state->recovery_displacements));
            state->recovery_count = 0;
            state->immobile_warmup = 0;
            state->class_frames = 0;
        }
    }
    if (transition) {
        state->class = 2;
        state->immobile_warmup = 1;
        clear_events(state);
        state->class_x = current->x;
        state->class_y = current->y;
        state->immobile = false;
        state->class_frames = 0;
        memset(state->usable, 0, sizeof(state->usable));
        state->displacement = 0.0f;
        state->previous_displacement = 0.0f;
        state->event_threshold = 3;
    }
    return state->class;
}

static void update_vote(Fp2RadarPosture *state, uint8_t vote) {
    size_t start = 0;
    if (state->vote_count == FP2_RADAR_POSTURE_VOTES) {
        memmove(state->votes, state->votes + 1, (FP2_RADAR_POSTURE_VOTES - 1) * sizeof(*state->votes));
        state->votes[FP2_RADAR_POSTURE_VOTES - 1] = vote;
        if (vote != 1) {
            if (state->votes[FP2_RADAR_POSTURE_VOTES - 2] == vote) {
                for (size_t i = 0; i < FP2_RADAR_POSTURE_VOTES; ++i) {
                    state->votes[i] = vote;
                }
            }
            start = 48;
        }
    } else {
        state->votes[state->vote_count++] = vote;
    }
    state->pose = fp2_radar_vote_pose(state->votes + start, state->vote_count - start);
}

uint8_t fp2_radar_posture_step(Fp2RadarPosture *state, const Fp2RadarPosturePoint *points, size_t count,
                               bool has_support, uint8_t moving_points) {
    Fp2RadarPostureObservation sample;
    if (observe(points, count, &sample) && append_observation(state, &sample, moving_points)) {
        state->ready = true;
    }
    if (state->ready) {
        if (has_support) {
            const uint8_t result = classify(state);
            update_vote(state, result == 1 ? 2 : 1);
        } else {
            append_event(state, false);
        }
    }
    return state->pose;
}
