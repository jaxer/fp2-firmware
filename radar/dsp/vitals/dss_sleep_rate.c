#include "dss_sleep_rate.h"

#include "dss_math.h"
#include "dss_sleep_peaks.h"

static const double bin_rate = 0x1.ac91d14e3bcd3p+0;

static double peak_reciprocal(float power);

static void advance_activity(Fp2DssSleepBreathingRate *state, float activity) {
    if (state->activity_age == 0) {
        state->activity_held = activity == 1.0f;
        state->activity_age = state->activity_held;
    } else if (activity != 0.0f) {
        state->activity_age = 1;
    } else {
        const uint8_t age = (uint8_t)(state->activity_age + 1u);
        state->activity_age = age < 20 ? age : 0;
        if (state->activity_age == 0) {
            state->activity_held = 0;
        }
    }
}

static bool near_harmonic(const Fp2DssSleepBreathingPeaks *peaks) {
    unsigned remainder = peaks->secondary_bin;
    if (peaks->primary_bin == 0 || remainder == 0) {
        return false;
    }
    while (remainder >= peaks->primary_bin) {
        remainder -= peaks->primary_bin;
    }
    return remainder < 2;
}

void fp2_dss_sleep_breathing_rate_logged(const float power[FP2_DSS_SLEEP_BREATHING_BINS],
                                        float activity, uint8_t qualifier,
                                        Fp2DssSleepBreathingRate *state, Fp2DssSleepRate *result,
                                        Fp2DssSleepVitalLog *log) {
    advance_activity(state, activity);
    state->qualifier = qualifier;
    Fp2DssSleepBreathingPeaks peaks;
    fp2_dss_sleep_breathing_peaks(power, &peaks);
    const double primary_rate = (double)peaks.primary_bin * bin_rate;
    const float raw = (float)primary_rate;
    float candidate = raw;
    bool stable = false;
    if (state->samples < FP2_DSS_SLEEP_BREATH_HISTORY) {
        state->recent[state->samples++] = raw;
        if (state->previous_rate > 0.0f) {
            candidate = state->previous_rate * 0x1.e66666p-1f + raw * 0x1.9999ap-5f;
        }
    } else {
        float descending[FP2_DSS_SLEEP_BREATH_HISTORY];
        for (size_t sample = 0; sample + 1 < FP2_DSS_SLEEP_BREATH_HISTORY; ++sample) {
            state->recent[sample] = state->recent[sample + 1];
        }
        state->recent[FP2_DSS_SLEEP_BREATH_HISTORY - 1] = raw;
        for (size_t sample = 0; sample < FP2_DSS_SLEEP_BREATH_HISTORY; ++sample) {
            const float rate = state->recent[sample];
            size_t position = sample;
            while (position > 0 && rate > descending[position - 1]) {
                descending[position] = descending[position - 1];
                --position;
            }
            descending[position] = rate;
        }
        candidate = state->previous_rate * 0x1.99999ap-1f + descending[2] * 0x1.999998p-3f;
        stable = descending[4] > 0.0f && descending[0] - descending[4] < 4.0f;
    }

    // The native gate divides the sum of 19 bins and compares the mean to 3.
    *result = (Fp2DssSleepRate){state->previous_rate, 0.0f};
    if (qualifier != 0 && peaks.band_sum > 57.0f) {
        result->rate = candidate;
        const bool confident = state->activity_held == 0 && (near_harmonic(&peaks) || stable);
        result->confidence = confident ? 100.0f : 50.0f;
    }
    state->previous_rate = result->rate;
    if (log) {
        const float energy = (float)((double)peaks.band_sum * peak_reciprocal(19.0f));
        fp2_dss_sleep_vital_log_breath(log, raw, result->rate, peaks.primary_power, primary_rate,
                                      peaks.secondary_power, (double)peaks.secondary_bin * bin_rate, energy);
    }
}

void fp2_dss_sleep_breathing_rate(const float power[FP2_DSS_SLEEP_BREATHING_BINS],
                                 float activity, uint8_t qualifier,
                                 Fp2DssSleepBreathingRate *state, Fp2DssSleepRate *result) {
    fp2_dss_sleep_breathing_rate_logged(power, activity, qualifier, state, result, NULL);
}

static double peak_reciprocal(float power) {
    // Use a normalized denominator so the hardware reciprocal estimate stays
    // in the normal range. Three refinements preserve the binary32 quotient.
    union {
        float value;
        uint32_t bits;
    } mantissa = {.value = power};
    union {
        double value;
        uint64_t bits;
    } scale = {.bits = (uint64_t)(1023u + 127u - (mantissa.bits >> 23)) << 52};
    mantissa.bits = (mantissa.bits & UINT32_C(0x7fffff)) | UINT32_C(0x3f800000);
    double reciprocal = reciprocal_estimate(mantissa.value);
    for (unsigned iteration = 0; iteration < 3; ++iteration) {
        reciprocal *= 2.0 - (double)mantissa.value * reciprocal;
    }
    return reciprocal * scale.value;
}

static void select_heartbeat_band(const float *power, uint16_t lower, uint16_t limit,
                                  Fp2DssSleepHeartbeatBand *band, Fp2DssSleepVitalLog *log) {
    enum { LOCAL_PEAKS = FP2_DSS_SLEEP_HEARTBEAT_BINS / 2 };
    uint16_t bins[LOCAL_PEAKS];
    float heights[LOCAL_PEAKS];
    const size_t count = fp2_dss_sleep_local_peaks(power, lower, limit, bins, heights, LOCAL_PEAKS);
    float maximum = 0.0f;
    float second = 0.0f;
    for (size_t peak = 0; peak < count; ++peak) {
        if (heights[peak] > maximum) {
            second = maximum;
            maximum = heights[peak];
        } else if (heights[peak] > second) {
            second = heights[peak];
        }
    }
    if (log) {
        fp2_dss_sleep_vital_log_peaks(log, lower == 55, (unsigned)count, maximum, second);
    }

    band->count = 0;
    if (maximum > 0.0f) {
        const double reciprocal = peak_reciprocal(maximum);
        for (size_t peak = 0; peak < count; ++peak) {
            const float relative = (float)((double)heights[peak] * reciprocal);
            heights[peak] = relative * 100.0f;
        }
        for (float threshold = 99.0f; threshold > 1.0f && band->count < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES;
             threshold -= 1.0f) {
            for (size_t peak = 0; peak < count; ++peak) {
                if (heights[peak] <= threshold || heights[peak] <= 20.0f) {
                    continue;
                }
                bool separated = true;
                for (uint8_t prior = 0; prior < band->count; ++prior) {
                    const int distance = (int)bins[peak] - (int)band->bins[prior];
                    if (distance > -5 && distance < 5) {
                        separated = false;
                        break;
                    }
                }
                if (separated) {
                    band->bins[band->count] = bins[peak];
                    band->heights[band->count++] = heights[peak];
                }
                heights[peak] = 0.0f;
                break;
            }
        }
    }
    for (uint8_t peak = band->count; peak < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES; ++peak) {
        band->bins[peak] = 0;
        band->heights[peak] = 0.0f;
    }
}

static void heartbeat_candidates(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS], uint8_t qualifier,
                                 Fp2DssSleepHeartbeatCandidates *result, Fp2DssSleepVitalLog *log) {
    const uint16_t lower_limit = qualifier <= 2 ? 57 : (qualifier < 5 ? 49 : 45);
    select_heartbeat_band(power, 27, lower_limit, &result->lower, log);
    select_heartbeat_band(power, 55, 147, &result->upper, log);
    float sum = 0.0f;
    for (size_t bin = 28; bin < 146; ++bin) {
        sum += power[bin];
    }
    result->band_sum = sum;
}

void fp2_dss_sleep_heartbeat_candidates(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS],
                                       uint8_t qualifier, Fp2DssSleepHeartbeatCandidates *result) {
    heartbeat_candidates(power, qualifier, result, NULL);
}

static unsigned bin_distance(unsigned left, unsigned right) {
    return left > right ? left - right : right - left;
}

static unsigned vote_weight(unsigned rank, unsigned distance) {
    const unsigned weight = rank < 2 ? 3 - rank : 1;
    return distance < weight ? weight - distance : 0;
}

static unsigned score_hypothesis(unsigned candidate, unsigned upper_rank,
                                 const Fp2DssSleepHeartbeatBand *lower, uint8_t qualifier) {
    unsigned score = 0;
    for (unsigned rank = 0; rank < lower->count; ++rank) {
        const unsigned bin = lower->bins[rank];
        const unsigned distance = bin_distance(candidate, bin);
        score += vote_weight(upper_rank, distance);
        if (bin >= 30 || qualifier > 2) {
            score += vote_weight(rank, distance);
        }
    }
    return score;
}

void fp2_dss_sleep_heartbeat_votes(const Fp2DssSleepHeartbeatCandidates *candidates,
                                  uint8_t qualifier, Fp2DssSleepHeartbeatVotes *votes) {
    const Fp2DssSleepHeartbeatBand *upper = &candidates->upper;
    const Fp2DssSleepHeartbeatBand *lower = &candidates->lower;
    for (unsigned rank = 0; rank < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES; ++rank) {
        votes->bins[rank] = 0;
        votes->scores[rank] = 0;
    }
    votes->selected_bin = 0;
    votes->highest_score = 0;
    const unsigned difference = bin_distance(upper->bins[0], upper->bins[1]);
    if (upper->count >= 2 && difference >= 29 && difference < 56 &&
        (double)upper->heights[1] > (double)upper->heights[0] * 0x1.999999999999ap-1 &&
        (double)lower->heights[0] < (double)upper->heights[1] * 0.5) {
        votes->bins[0] = votes->selected_bin = (uint16_t)difference;
        votes->scores[0] = votes->highest_score = 255;
        return;
    }
    for (unsigned rank = 0; rank < upper->count; ++rank) {
        const unsigned half = (upper->bins[rank] + 1u) / 2u;
        const unsigned third = (upper->bins[rank] + 1u) / 3u;
        const unsigned half_score = score_hypothesis(half, rank, lower, qualifier);
        const unsigned third_score = score_hypothesis(third, rank, lower, qualifier);
        const unsigned score = third_score > half_score ? third_score : half_score;
        const unsigned bin = third_score > half_score ? third : half;
        votes->scores[rank] = (uint16_t)score;
        votes->bins[rank] = (uint16_t)bin;
        if (rank == 0 || score > votes->highest_score) {
            votes->highest_score = (uint16_t)score;
            votes->selected_bin = (uint16_t)bin;
        }
    }
}

typedef struct {
    uint16_t proposed;
    uint16_t current;
} TrackedHeartbeat;

static void prefer_nearby(uint16_t candidate, uint16_t previous, unsigned *distance, uint16_t *selected) {
    const unsigned difference = bin_distance(candidate, previous);
    if (difference <= *distance) {
        *distance = difference;
        *selected = candidate;
    }
}

static TrackedHeartbeat track_heartbeat(const Fp2DssSleepHeartbeatCandidates *candidates,
                                       const Fp2DssSleepHeartbeatVotes *votes,
                                       Fp2DssSleepHeartbeatRate *state) {
    const uint16_t *lower = candidates->lower.bins;
    const uint16_t *upper = candidates->upper.bins;
    const uint16_t previous = state->previous_bin;
    uint16_t score = votes->highest_score;
    uint16_t selected = score == 0 ? lower[0] : votes->selected_bin;
    if (previous == 0) {
        return (TrackedHeartbeat){selected, selected};
    }

    if (score == 0) {
        unsigned distance = 6;
        for (size_t peak = 0; peak < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES; ++peak) {
            prefer_nearby(lower[peak], previous, &distance, &selected);
        }
        for (size_t peak = 0; peak < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES; ++peak) {
            const uint16_t half = (uint16_t)((upper[peak] + 1u) / 2u);
            prefer_nearby(half, previous, &distance, &selected);
        }
        for (size_t peak = 0; peak < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES; ++peak) {
            const uint16_t third = (uint16_t)((upper[peak] + 1u) / 3u);
            prefer_nearby(third, previous, &distance, &selected);
        }
        score = bin_distance(selected, previous) <= 6;
    }

    unsigned distance = 6;
    for (size_t peak = 0; peak < FP2_DSS_SLEEP_HEARTBEAT_CANDIDATES; ++peak) {
        if (votes->scores[peak] == score) {
            prefer_nearby(votes->bins[peak], previous, &distance, &selected);
        }
    }
    if (bin_distance(selected, previous) <= 6) {
        state->mismatches = 0;
        return (TrackedHeartbeat){selected, selected};
    }
    if (state->mismatches == 10) {
        state->mismatches = 0;
        state->bin_count = 0;
        return (TrackedHeartbeat){selected, selected};
    }
    ++state->mismatches;
    distance = 6;
    prefer_nearby(lower[0], previous, &distance, &selected);
    prefer_nearby(lower[1], previous, &distance, &selected);
    return (TrackedHeartbeat){selected, previous};
}

static bool update_heartbeat_bins(Fp2DssSleepHeartbeatRate *state, uint16_t proposal, bool activity_held) {
    enum { BINS = FP2_DSS_SLEEP_HEART_BIN_HISTORY };
    state->previous_bin = proposal;
    if (state->bin_count < BINS) {
        if (!activity_held) {
            state->bins[state->bin_count++] = proposal;
        }
        return false;
    }

    if (!activity_held) {
        for (size_t bin = 0; bin + 1 < BINS; ++bin) {
            state->bins[bin] = state->bins[bin + 1];
        }
        state->bins[BINS - 1] = proposal;
    }
    uint16_t descending[BINS];
    for (size_t bin = 0; bin < BINS; ++bin) {
        const uint16_t value = state->bins[bin];
        size_t position = bin;
        while (position > 0 && value > descending[position - 1]) {
            descending[position] = descending[position - 1];
            --position;
        }
        descending[position] = value;
    }
    state->previous_bin = descending[BINS / 2];
    return descending[BINS - 1] > 0 && descending[0] - descending[BINS - 1] < 6;
}

static float mean_heartbeat_rate(Fp2DssSleepHeartbeatRate *state, float instantaneous) {
    enum { RATES = FP2_DSS_SLEEP_HEART_RATE_HISTORY };
    if (state->rate_count < RATES) {
        ++state->rate_count;
    }
    if (state->rate_cursor == RATES) {
        state->rate_cursor = 0;
    }
    state->rates[state->rate_cursor++] = (uint8_t)(unsigned)((double)instantaneous + 0.5);
    unsigned sum = 0;
    for (size_t sample = 0; sample < state->rate_count; ++sample) {
        sum += state->rates[sample];
    }
    const double reciprocal = peak_reciprocal((float)state->rate_count);
    const float average = (float)((double)sum * reciprocal);
    return (float)(unsigned)((double)average + 0.5);
}

void fp2_dss_sleep_heartbeat_rate_logged(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS],
                                        bool activity_held, uint8_t qualifier,
                                        Fp2DssSleepHeartbeatRate *state, Fp2DssSleepRate *result,
                                        Fp2DssSleepVitalLog *log) {
    Fp2DssSleepHeartbeatCandidates candidates;
    Fp2DssSleepHeartbeatVotes votes;
    heartbeat_candidates(power, qualifier, &candidates, log);
    fp2_dss_sleep_heartbeat_votes(&candidates, qualifier, &votes);
    const uint16_t previous = state->previous_bin;
    const TrackedHeartbeat tracked = track_heartbeat(&candidates, &votes, state);
    if (log) {
        fp2_dss_sleep_vital_log_track(log, tracked.proposed, tracked.current, previous, state->mismatches);
    }
    const bool stable = update_heartbeat_bins(state, tracked.proposed, activity_held);
    float instantaneous = (float)((double)tracked.current * bin_rate);
    if ((activity_held || qualifier == 0) && state->previous_rate > 0.0f) {
        instantaneous = state->previous_rate;
    }
    const float average = mean_heartbeat_rate(state, instantaneous);

    // The native gate divides the sum of 118 bins and compares the mean to 10.
    *result = (Fp2DssSleepRate){state->previous_rate, 0.0f};
    if (qualifier != 0 && candidates.band_sum > 1180.0f) {
        result->rate = average;
        result->confidence = !activity_held && stable ? 100.0f : 50.0f;
    }
    state->previous_rate = result->rate;
    if (log) {
        const float energy = (float)((double)candidates.band_sum * peak_reciprocal(118.0f));
        fp2_dss_sleep_vital_log_heart(log, instantaneous, result->rate, energy, activity_held, qualifier);
    }
}

void fp2_dss_sleep_heartbeat_rate(const float power[FP2_DSS_SLEEP_HEARTBEAT_BINS],
                                 bool activity_held, uint8_t qualifier,
                                 Fp2DssSleepHeartbeatRate *state, Fp2DssSleepRate *result) {
    fp2_dss_sleep_heartbeat_rate_logged(power, activity_held, qualifier, state, result, NULL);
}
