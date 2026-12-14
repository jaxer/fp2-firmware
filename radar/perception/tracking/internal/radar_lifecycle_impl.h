#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

static bool track_active(const Fp2RadarTrackLifecycle *track) {
    return track->status == 252 || track->status == 253;
}

static bool track_counted(const Fp2RadarTrackLifecycle *track) {
    return track_active(track) && track->counted && track->confirmed;
}

bool fp2_radar_track_occluded(const Fp2RadarTrackLifecycle *tracks, size_t count,
                               uint8_t slot, float x, float y, float width, bool require_dynamic) {
    const float slope = y / x;
    const double normalization = sqrt((double)(1.0f + slope * slope));
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarTrackLifecycle *other = &tracks[i];
        if (other->slot == slot || !(other->state[1] < y) || !track_counted(other)) {
            continue;
        }
        const float difference = slope * other->state[0] - other->state[1];
        const float distance = (float)(fabs((double)difference) / normalization);
        if (distance <= width && (!require_dynamic || other->dynamic_support != 0)) {
            return true;
        }
    }
    return false;
}

static bool track_near_another(const Fp2RadarTrackLifecycle *tracks, size_t count, uint8_t slot,
                               const float state[D], float radius, bool startup_hold) {
    if (startup_hold) {
        return false;
    }
    const float squared_radius = radius * radius;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarTrackLifecycle *other = &tracks[i];
        const float dx = state[0] - other->state[0];
        const float dy = state[1] - other->state[1];
        if (other->slot != slot && track_counted(other) && dy * dy + dx * dx < squared_radius) {
            return true;
        }
    }
    return false;
}



static bool track_mask_bit(const uint8_t *mask, uint32_t placement, const float state[D],
                           bool outside) {
    const int cell = zone_cell(placement, state[0], state[1]);
    return cell < 0 ? outside : mask && raw_bit(mask, cell);
}

static bool track_mask_configured(const uint8_t *mask) {
    if (mask) {
        for (size_t i = 0; i < FP2_RADAR_MASK_BYTES; ++i) {
            if (mask[i] != 0) {
                return true;
            }
        }
    }
    return false;
}

static bool near_timeout_label(const uint8_t *mask, uint32_t mount, const float position[2]) {
    for (int row = -1; row <= 1; ++row) {
        for (int col = -1; col <= 1; ++col) {
            if (fp2_radar_zone_contains(mask, mount, position[0] + 0.5f * (float)col,
                                        position[1] + 0.5f * (float)row)) {
                return true;
            }
        }
    }
    return false;
}

bool fp2_radar_update_timeout_learning(Fp2RadarTimeoutLearning *state, Fp2RadarTimeoutTrack *track,
                                        uint8_t mask[FP2_RADAR_MASK_BYTES], uint8_t *mode,
                                        uint32_t mount, uint32_t frame, bool departing) {
    enum { ADD = 1, REMOVE = 2, MAX_CONFIDENCE = 20 };
    if (!departing && (track->moved || track->age > 200)) {
        return false;
    }
    const float dx = track->center[0] - track->origin[0];
    const float dy = track->center[1] - track->origin[1];
    const bool near_origin = sqrtf(dy * dy + dx * dx) < 1.0f;
    const bool restricted = *mode == FP2_RADAR_TIMEOUT_ZONE_ENABLED ||
                            *mode == FP2_RADAR_TIMEOUT_ZONE_LEARNED_RESTRICTED;
    if (restricted && (state->previous_mode == 0 || state->previous_mode == FP2_RADAR_TIMEOUT_ZONE_LEARNED)) {
        memset(state->confidence, 0, sizeof(state->confidence));
        state->pending_change = 0;
    }
    state->previous_mode = *mode;
    if (!departing && near_origin) {
        return false;
    }

    const bool use_origin = !departing || (near_origin && !track->moved);
    const float *position = use_origin ? track->origin : track->center;
    const double column = floor((4.0 - (double)position[0]) * 2.0);
    const double row = floor((double)(position[1] + position[1]));
    if (!(column >= 0.0 && column < COLUMNS && row >= 0.0 && row < ROWS)) {
        return false;
    }
    const int cell = (int)row * COLUMNS + (int)column;
    uint8_t *confidence = &state->confidence[cell];
    const bool subtract = departing && use_origin && *confidence != 0;
    if (subtract) {
        --*confidence;
    } else if ((!departing || (near_origin && track->moved) || (!near_origin && *confidence != 0)) &&
               *confidence < MAX_CONFIDENCE) {
        ++*confidence;
    }
    if (!departing) {
        track->moved = true;
    }

    if (track_mask_configured(mask)) {
        if (state->pending_change == 0) {
            memcpy(state->candidate, mask, FP2_RADAR_MASK_BYTES);
        }
        for (int i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i) {
            if ((!subtract || i != cell) && raw_bit(state->candidate, i)) {
                state->confidence[i] = MAX_CONFIDENCE;
            }
        }
    }
    if (restricted && *confidence < MAX_CONFIDENCE) {
        if (fp2_radar_zone_contains(mask, mount, position[0], position[1]) ||
            !near_timeout_label(mask, mount, position)) {
            *confidence = 0;
        }
    }

    const bool marked = raw_bit(state->candidate, cell);
    if (!subtract && !marked && *confidence >= MAX_CONFIDENCE) {
        state->pending_change = ADD;
        set_raw_bit(state->candidate, cell);
    } else if (subtract && marked && *confidence >= MAX_CONFIDENCE - 1) {
        state->pending_change = REMOVE;
        state->candidate[cell / 8] &= (uint8_t)~(0x80u >> (cell % 8));
    }
    const uint32_t elapsed = frame - state->last_publish_frame;
    const bool add_due = state->pending_change == ADD && elapsed >= 4000;
    const bool remove_due = state->pending_change == REMOVE && elapsed >= 576000;
    if (!add_due && !remove_due) {
        return false;
    }
    state->last_publish_frame = frame;
    state->pending_change = 0;
    if (*mode != FP2_RADAR_TIMEOUT_ZONE_ENABLED &&
        memcmp(mask, state->candidate, FP2_RADAR_MASK_BYTES) == 0) {
        return false;
    }
    for (size_t i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i) {
        if (state->confidence[i] != 0 && state->confidence[i] < 10) {
            --state->confidence[i];
        }
    }
    if (*mode == FP2_RADAR_TIMEOUT_ZONE_ENABLED) {
        return false;
    }
    memcpy(mask, state->candidate, FP2_RADAR_MASK_BYTES);
    if (!track_mask_configured(mask)) {
        *mode = 0;
    } else if (*mode != FP2_RADAR_TIMEOUT_ZONE_LEARNED_RESTRICTED) {
        *mode = FP2_RADAR_TIMEOUT_ZONE_LEARNED;
    }
    return true;
}

static size_t counted_tracks(const Fp2RadarTrackLifecycle *tracks, size_t count, bool reference_only) {
    size_t result = 0;
    for (size_t i = 0; i < count; ++i) {
        result += track_counted(&tracks[i]) && (!reference_only || tracks[i].reference_class != 0);
    }
    return result;
}


bool fp2_radar_confirm_track(Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
                             const Fp2RadarTrackLifecycleConfig *config,
                             uint8_t *startup_hold, bool *startup_cleared) {
    Fp2RadarTrackLifecycle *track = &tracks[index];
    if (fp2_radar_track_occluded(tracks, count, track->slot, track->state[0], track->state[1], 0.5f, true)
    ) {
        ++track->occluded_passes;
        if (track->occluded_passes > 4) {
            track->counted = false;
        }
    }
    const float dx = track->state[0] - track->origin_x;
    const float dy = track->state[1] - track->origin_y;
    const float displacement = sqrtf(dy * dy + dx * dx);
    const bool nearby = track_near_another(tracks, count, track->slot, track->state, 1.0f, *startup_hold);
    const uint32_t moving = track->movement_passes;
    const bool young = track->age <= 7;
    const bool nearby_support = moving >= 2 && nearby;
    if (!track_mask_configured(config->timeout_mask)) {
        const bool enough_movement = moving >= (young ? 3u : 7u) || nearby_support;
        if (enough_movement) {
            track->reference_class = 0;
            if (*startup_hold || displacement >= 0.5f || track->seeded) {
                track->confirmed = true;
            }
        }
    } else if (track->reference_class == 1) {
        if (!young) {
            track->reference_class = 0;
        } else if (moving >= 3 || nearby_support || (*startup_hold && moving >= 2)) {
            track->confirmed = true;
        }
    } else if ((young && ((track->seeded && moving >= 3) || (moving >= 5 && displacement >= 1.0f))) ||
               (!track->seeded && moving >= 12 && displacement >= 0.5f) || nearby_support) {
        track->confirmed = true;
        track->reference_class = 2;
    }

    if (track->confirmation_hold != 0 &&
        track_mask_bit(config->room_mask, config->placement, track->state, true) && track->confirmed) {
        track->confirmed = false;
        track->confirmation_hold = 2;
    }
    *startup_cleared = false;
    if (track->confirmed) {
        track->confirmation_hold = 0;
        *startup_cleared = *startup_hold != 0;
        if (*startup_cleared) {
            *startup_hold = 0;
            memcpy(track->last_room_state, track->state, sizeof(track->state));
        }
    }
    return track->confirmed;
}

bool fp2_radar_track_miss_timeout(Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
                                  const Fp2RadarTrackLifecycleConfig *config) {
    Fp2RadarTrackLifecycle *track = &tracks[index];
    const uint32_t missed = track->missed_passes;
    bool timed_out = false;
    if (missed == 0) {
        track->missed_run = 0;
        ++track->observed_passes;
    } else {
        ++track->missed_run;
        if (counted_tracks(tracks, count, false) == 1) {
            timed_out = missed > config->single_track_timeout;
        } else if (missed > config->general_timeout) {
            const bool may_extend = missed < config->occluded_timeout && track->counted && track->confirmed;
            timed_out = !may_extend ||
                        !fp2_radar_track_occluded(tracks, count, track->slot,
                                                 track->state[0], track->state[1], 0.5f, false) ||
                        track_mask_bit(config->timeout_mask, config->placement, track->state, false) ||
                        track_mask_bit(config->timeout_mask, config->placement, track->last_room_state, false);
        }
    }
    if (track->missed_run > track->longest_miss) {
        track->longest_miss = track->missed_run;
    }
    if (track->dynamic_support > track->peak_dynamic_support) {
        track->peak_dynamic_support = (uint8_t)track->dynamic_support;
    }
    if (track->static_support > track->peak_static_support) {
        track->peak_static_support = (uint8_t)track->static_support;
    }
    return timed_out;
}

void fp2_radar_push_track_history(uint8_t history[FP2_RADAR_TRACK_HISTORY_BYTES], bool supported) {
    unsigned carry = supported ? 0x80u : 0u;
    for (size_t i = 0; i < FP2_RADAR_TRACK_HISTORY_BYTES; ++i) {
        const unsigned previous = history[i];
        history[i] = (uint8_t)(carry | (previous >> 1));
        carry = (previous & 1u) << 7;
    }
}

void fp2_radar_track_missed_rates(const uint8_t history[FP2_RADAR_TRACK_HISTORY_BYTES], uint32_t age,
                                  const uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS],
                                  uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS]) {
    const unsigned max_age = FP2_RADAR_TRACK_HISTORY_BYTES * 8u;
    const unsigned bytes = (age < max_age ? age + 8 : max_age) / 8;
    unsigned observed = 0;
    memset(rates, 0, sizeof(*rates) * FP2_RADAR_TRACK_HISTORY_WINDOWS);
    for (unsigned i = 0; i < bytes; ++i) {
        unsigned bits = history[i];
        bits -= (bits >> 1) & 0x55u;
        bits = (bits & 0x33u) + ((bits >> 2) & 0x33u);
        observed += (bits + (bits >> 4)) & 0x0fu;
        for (size_t j = 0; j < FP2_RADAR_TRACK_HISTORY_WINDOWS; ++j) {
            const unsigned window = windows[j];
            // The window includes the entire byte containing its end.
            if (window != 0 && i == (window - 1) / 8 && observed < window) {
                const float missed = (float)(window - observed) / (float)window;
                rates[j] = (uint16_t)(1000.0f * missed + 0.5f);
            }
        }
    }
}

Fp2RadarTrackRetirement fp2_radar_track_reference_timeout(
    const Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
    const Fp2RadarTrackLifecycleConfig *config,
    const uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS], Fp2RadarTrackRetirement decision) {
    const Fp2RadarTrackLifecycle *track = &tracks[index];
    if (!track->counted || !track->confirmed || !track_mask_configured(config->timeout_mask)) {
        return decision;
    }
    if (counted_tracks(tracks, count, true) == 0) {
        return decision;
    }

    const uint32_t placement = config->placement;
    const bool current_masked = track_mask_bit(config->room_mask, placement, track->state, true);
    if (track_mask_bit(config->timeout_mask, placement, track->state, false) ||
        (current_masked && track_mask_bit(config->timeout_mask, placement, track->last_room_state, false))) {
        if (track->missed_passes > config->timeout_region_timeout) {
            return FP2_RADAR_RETIRE_TIMEOUT_REGION;
        }
        return decision;
    }
    const size_t rate = track->reference_class == 1 ? 1 : 4;
    if (decision == FP2_RADAR_RETIRE_TIMEOUT && rates[rate] < config->minimum_missed_permille) {
        const bool current_unzoned = first_zone(config->zones, config->zone_count, placement,
                                                track->state[0], track->state[1]) == 0;
        const bool saved_unzoned = current_masked &&
                                  first_zone(config->zones, config->zone_count, placement,
                                             track->last_room_state[0], track->last_room_state[1]) == 0;
        if (current_unzoned || saved_unzoned) {
            return FP2_RADAR_KEEP_TRACK;
        }
    }
    return decision;
}

static Fp2RadarTrackRetirement step_early_lifecycle(
    Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
    const Fp2RadarTrackLifecycleConfig *config, Fp2RadarTrackLifecycleState *state,
    const Fp2RadarTrackSupportHistory *history, bool *startup_cleared,
    uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS]) {
    Fp2RadarTrackLifecycle *track = &tracks[index];
    const bool reference = track_mask_configured(config->timeout_mask);
#define confirmation_age config->confirmation_age
    const float x = track->state[0];
    const float y = track->state[1];
    *startup_cleared = false;

    if (track->age > confirmation_age && track_active(track) && !track->counted &&
        counted_tracks(tracks, count, reference) != 0) {
        const float dx = x - track->visibility_origin_x;
        const float dy = y - track->visibility_origin_y;
        if (fp2_radar_track_occluded(tracks, count, track->slot, x, y, 1.0f, false)) {
            track->visibility_origin_x = x;
            track->visibility_origin_y = y;
        } else if (sqrtf(dy * dy + dx * dx) >= 1.0f) {
            track->counted = true;
            ++state->counted_tracks;
            state->counted_reference_tracks += reference;
        }
    }

    Fp2RadarTrackRetirement decision = FP2_RADAR_KEEP_TRACK;
    if (fp2_radar_track_miss_timeout(tracks, count, index, config)) {
        decision = FP2_RADAR_RETIRE_TIMEOUT;
    }
    if (!track->confirmed && track_active(track) && track->age <= confirmation_age) {
        if (!fp2_radar_confirm_track(tracks, count, index, config, &state->startup_hold, startup_cleared) &&
            track->age == confirmation_age) {
            decision = FP2_RADAR_RETIRE_UNCONFIRMED;
        }
        if (!track->counted) {
            track->visibility_origin_x = x;
            track->visibility_origin_y = y;
        }
    }
    if (!track->confirmed && track_active(track) && track->confirmation_hold == 2 &&
        !track_mask_bit(config->room_mask, config->placement, track->state, true)) {
        memcpy(track->last_room_state, track->state, sizeof(track->state));
        track->confirmed = true;
        track->confirmation_hold = 0;
        state->startup_hold = 0;
    }

    fp2_radar_track_missed_rates(history->passes, track->age, history->windows, rates);
    return fp2_radar_track_reference_timeout(tracks, count, index, config, rates, decision);
}
#undef confirmation_age


Fp2RadarTrackRetirement fp2_radar_step_early_lifecycle(
    Fp2RadarTrackLifecycle *tracks, size_t count, size_t index,
    const Fp2RadarTrackLifecycleConfig *config, Fp2RadarTrackLifecycleState *state,
    const Fp2RadarTrackSupportHistory *history, bool *startup_cleared) {
    uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS];
    return step_early_lifecycle(tracks, count, index, config, state, history, startup_cleared, rates);
}

Fp2RadarTrackRetirement fp2_radar_track_fallback_timeout(
    Fp2RadarTrackLifecycle *track, const Fp2RadarTrackLifecycleConfig *config,
    Fp2RadarTrackRetirement decision) {
    const uint8_t *const mask = config->fallback_mask;
    const uint32_t placement = config->placement;
    const bool current_masked = track_mask_bit(mask, placement, track->state, true);
    if (track->status >= 254) {
        if (current_masked) {
            track->unmasked_inactive_passes = 0;
        } else if (++track->unmasked_inactive_passes > 5) {
            decision = FP2_RADAR_RETIRE_INACTIVE;
        }
    }

    if (track->counted && track->confirmed && track_mask_configured(mask)) {
        if (track->zone == 0 &&
            (current_masked || track_mask_bit(mask, placement, track->last_room_state, true))) {
            ++track->masked_outside_zone_passes;
        } else {
            track->masked_outside_zone_passes = 0;
        }
        if (track->masked_outside_zone_passes >= config->masked_outside_zone_timeout) {
            decision = FP2_RADAR_RETIRE_MASKED_OUTSIDE_ZONE;
        }
    }
    return decision;
}

bool fp2_radar_track_stationary(const float (*positions)[2], uint32_t observations, float radius) {
    enum { SAMPLES = 10 };
    if (observations < SAMPLES) {
        return false;
    }
    float mean_x = 0.0f;
    float mean_y = 0.0f;
    for (size_t i = 0; i < SAMPLES; ++i) {
        mean_x = positions[i][0] + mean_x;
        mean_y = positions[i][1] + mean_y;
    }
    mean_x /= SAMPLES;
    mean_y /= SAMPLES;
    const float limit = radius * radius;
    for (size_t i = 0; i < SAMPLES; ++i) {
        const float dx = mean_x - positions[i][0];
        const float dy = mean_y - positions[i][1];
        if (dy * dy + dx * dx > limit) {
            return false;
        }
    }
    return true;
}

static bool near_timeout_region(const Fp2RadarTrackLifecycleConfig *room, const float state[D], float margin) {
    const int center = zone_cell(room->placement, state[0], state[1]);
    if (center >= 0 && room->timeout_mask && raw_bit(room->timeout_mask, center)) {
        return true;
    }
    const float x[] = {state[0] + margin, state[0] - margin};
    const float y[] = {state[1] + margin, state[1] - margin};
    for (size_t row = 0; row < 2; ++row) {
        for (size_t col = 0; col < 2; ++col) {
            const int cell = zone_cell(room->placement, x[col], y[row]);
            if (cell >= 0 && room->timeout_mask && raw_bit(room->timeout_mask, cell)) {
                return true;
            }
        }
    }
    return false;
}

static uint8_t update_reference_mask(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                                      bool configured, float margin) {
    const bool changed = pool->reference_mask_seen && pool->previous_reference_mask != configured;
    pool->reference_mask_seen = true;
    pool->previous_reference_mask = configured;
    uint8_t startup_cleared_slot = UINT8_MAX;
    if (!changed) {
        return startup_cleared_slot;
    }

    pool->lifecycle.counted_reference_tracks = 0;
    for (size_t i = 0; i < pool->active_count; ++i) {
        Fp2RadarTrackLifecycle *track = &pool->active[i];
        if (!track_counted(track)) {
            continue;
        }
        track->reference_class = 0;
        if (configured) {
            const float origin[D] = {track->origin_x, track->origin_y};
            const bool inside = near_timeout_region(room, origin, margin);
            track->reference_class = inside ? 1 : 2;
            if (inside) {
                pool->estimates[track->slot].persistence = 100;
            }
            ++pool->lifecycle.counted_reference_tracks;
        }
        if (pool->lifecycle.startup_hold && !track_mask_bit(room->room_mask, room->placement, track->state, true)) {
            pool->lifecycle.startup_hold = 0;
            startup_cleared_slot = track->slot;
            memcpy(track->last_room_state, track->state, sizeof(track->state));
        }
    }
    return startup_cleared_slot;
}
