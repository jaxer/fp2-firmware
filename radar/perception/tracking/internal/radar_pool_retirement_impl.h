#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

static void person_slots(const Fp2RadarTrackPool *pool, bool enabled,
                         Fp2RadarPersonSlot slots[FP2_RADAR_TRACK_SLOTS],
                         Fp2RadarPersonFrame frames[FP2_RADAR_TRACK_SLOTS]) {
    for (size_t i = 0; i < pool->active_count; ++i) {
        const Fp2RadarTrackLifecycle *track = &pool->active[i];
        const Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
        frames[i] = (Fp2RadarPersonFrame){
            .center = {track->state[0], track->state[1]},
            .origin = {track->origin_x, track->origin_y},
            .zone = estimate->population_zone,
            .previous_pose = estimate->pose,
            .enabled = enabled,
            .confirmed = track->confirmed,
            .counted = track->counted,
            .zone_has_one_track = pool->zone_population[estimate->population_zone] == 1,
        };
        slots[i] = (Fp2RadarPersonSlot){.track = &pool->person_tracks[track->slot],
                                      .frame = &frames[i], .slot = track->slot};
    }
}

static void detach_person_track(Fp2RadarTrackPool *pool, size_t index) {
    if (pool->person_tracks) {
        Fp2RadarPersonSlot slots[FP2_RADAR_TRACK_SLOTS];
        Fp2RadarPersonFrame frames[FP2_RADAR_TRACK_SLOTS];
        person_slots(pool, false, slots, frames);
        fp2_radar_person_track_retire(slots, pool->active_count, index);
    }
}

static void recycle_track(Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room) {
    const Fp2RadarTrackLifecycle *track = &pool->active[index];
    if (track_active(track) && track->counted) {
        Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
        const uint8_t zone = estimate->population_zone;
        if ((estimate->population_zones & (1u << zone)) && pool->zone_population[zone]) {
            --pool->zone_population[zone];
        }
        estimate->population_zones = 0;
        --pool->lifecycle.counted_tracks;
        pool->lifecycle.counted_reference_tracks -= track_mask_configured(room->timeout_mask);
    }
    pool->free_slots[pool->free_count++] = track->slot;
    --pool->active_count;
    memmove(pool->active + index, pool->active + index + 1,
            (pool->active_count - index) * sizeof(*pool->active));
}

bool fp2_radar_remove_track(Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room) {
    if (index >= pool->active_count) {
        return false;
    }
    detach_person_track(pool, index);
    recycle_track(pool, index, room);
    return true;
}

void fp2_radar_age_retained_tracks(Fp2RadarTrackPool *pool) {
    for (size_t i = 0; i < FP2_RADAR_TRACK_SLOTS; ++i) {
        Fp2RadarRetainedTrack *saved = &pool->retained_tracks[i];
        if (saved->active && (saved->remaining == 0 || --saved->remaining == 0)) {
            saved->active = false;
            if (pool->retained_count != 0) {
                --pool->retained_count;
            }
        }
    }
}

static bool save_track_reference(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycle *track,
                                  const Fp2RadarTrackLifecycleConfig *room, float margin) {
    Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    if (pool->person_tracks) {
        const Fp2RadarPersonTrack *person = &pool->person_tracks[track->slot];
        if (person->initialized && person->subtype != FP2_RADAR_PERSON_OTHER &&
            (person->reference_armed || person->reported_subtype != FP2_RADAR_PERSON_OTHER)) {
            estimate->retained_track = -1;
            return false;
        }
    }
    const float x = track->state[0];
    const float y = track->state[1];
    const uint32_t remaining = near_timeout_region(room, track->state, margin) ? 2000 : 24000;
    int8_t index = -1;
    for (uint8_t i = 0; i < FP2_RADAR_TRACK_SLOTS; ++i) {
        const Fp2RadarRetainedTrack *saved = &pool->retained_tracks[i];
        const float dx = x - saved->x;
        const float dy = y - saved->y;
        if (saved->active && dy * dy + dx * dx < 0.25f) {
            pool->retained_tracks[i] = (Fp2RadarRetainedTrack){x, y, remaining, true};
            estimate->retained_track = (int8_t)i;
            return false;
        }
    }
    if (index < 0 && pool->retained_count < FP2_RADAR_TRACK_SLOTS) {
        ++pool->retained_count;
        for (uint8_t i = 0; i < FP2_RADAR_TRACK_SLOTS; ++i) {
            if (!pool->retained_tracks[i].active) {
                index = (int8_t)i;
                break;
            }
        }
    } else if (index < 0) {
        uint32_t shortest = 24000;
        for (uint8_t i = 0; i < FP2_RADAR_TRACK_SLOTS; ++i) {
            const Fp2RadarRetainedTrack *saved = &pool->retained_tracks[i];
            const float state[D] = {saved->x, saved->y};
            if (saved->remaining <= shortest && !near_timeout_region(room, state, margin)) {
                shortest = saved->remaining;
                index = (int8_t)i;
            }
        }
    }
    if (index >= 0) {
        pool->retained_tracks[index] = (Fp2RadarRetainedTrack){x, y, remaining, true};
    }
    estimate->retained_track = index;
    return true;
}

static void save_reference_pose(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycle *track) {
    const Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    if (estimate->retained_track >= 0) {
        pool->retained_poses[estimate->retained_track] = (Fp2RadarRetainedPose){
            .x = track->state[0], .y = track->state[1], .remaining = 24000, .pose = estimate->pose, .active = true,
        };
    }
}

static bool retain_expiring_track(const Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycle *track,
                                  const Fp2RadarTrackLifecycleConfig *room) {
    if (near_timeout_region(room, track->state, 0.5f)) {
        return false;
    }
    for (size_t i = 0; i < pool->active_count; ++i) {
        const Fp2RadarTrackLifecycle *other = &pool->active[i];
        const Fp2RadarTrackEstimate *estimate = &pool->estimates[other->slot];
        const float dx = track->state[0] - other->state[0];
        const float dy = track->state[1] - other->state[1];
        if (other != track && other->zone == track->zone && other->counted && other->confirmed &&
            estimate->persistence >= 80 && estimate->retirement_reason == 0 && dy * dy + dx * dx < 4.0f) {
            return true;
        }
    }
    return false;
}

void fp2_radar_reset_track_queue(Fp2RadarTrackPool *pool) {
    for (size_t i = 0; i < pool->active_count; ++i) {
        pool->free_slots[pool->free_count++] = pool->active[i].slot;
    }
    pool->active_count = 0;
    pool->lifecycle = (Fp2RadarTrackLifecycleState){.startup_hold = UINT8_MAX};
    pool->next_id = 0;
    pool->birth_cooldown = 1;
}

static void track_motion(Fp2RadarTrackPool *pool, uint8_t slot, const float state[D],
                         const Fp2RadarTrackDepartureConfig *config, bool departure, size_t count,
                         Fp2RadarTrackDeparture *events) {
    if (count == 0 || (pool->person_tracks && pool->person_tracks[slot].subtype != FP2_RADAR_PERSON_OTHER)) {
        return;
    }
    const float x = state[0], y = state[1];
    if (count == 1) {
        uint8_t motion = departure ? 1 : 0;
        if (config->directional_motion && x != 0.0f) {
            motion = x < 0.0f ? (departure ? 3 : 4) : (departure ? 5 : 2);
        }
        events->motion[events->motion_count++] = motion;
    }
    const float range = sqrtf(y * y + x * x);
    if (departure && pool->near_range_tracks[slot] && range >= (float)config->near_range + 1.0f) {
        events->motion[events->motion_count++] = 7;
    }
    const bool near = !departure && range < (float)config->near_range;
    if (near) {
        events->motion[events->motion_count++] = 6;
    }
    pool->near_range_tracks[slot] = near;
}


bool fp2_radar_retire_track(Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room,
                            const Fp2RadarTrackDepartureConfig *config, Fp2RadarPointHistory *history,
                            Fp2RadarTrackRetirement decision, bool forced, Fp2RadarTrackDeparture *departure) {
    *departure = (Fp2RadarTrackDeparture){0};
    if (index >= pool->active_count || (!forced && decision == FP2_RADAR_KEEP_TRACK)) {
        return false;
    }
    Fp2RadarTrackLifecycle *track = &pool->active[index];
    Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    if (!forced && (decision == FP2_RADAR_RETIRE_TIMEOUT || decision == FP2_RADAR_RETIRE_STATIONARY) &&
        estimate->persistence >= 80 && track->counted && track->confirmed &&
        retain_expiring_track(pool, track, room)) {
        return false;
    }
    if (forced && (!track_counted(track) || pool->lifecycle.startup_hold)) {
        return false;
    }
    detach_person_track(pool, index);
    if (track_counted(track) && pool->lifecycle.startup_hold == 0) {
        if (!forced) {
            if (estimate->persistence >= 80) {
                save_track_reference(pool, track, room, config->timeout_region_margin);
            }
            save_reference_pose(pool, track);
        }
        const bool reference = track_mask_configured(room->timeout_mask);
        const size_t count = counted_tracks(pool->active, pool->active_count, reference);
        track_motion(pool, track->slot, track->state, config, true, count, departure);
        if (count == 1) {
            departure->empty_report = true;
            fp2_radar_reset_track_queue(pool);
            memset(pool->zone_population, 0, sizeof(pool->zone_population));
            memset(pool->timeout_departures, 0, sizeof(pool->timeout_departures));
            memset(history->visits, 0, sizeof(history->visits));
            return true;
        }
        if (!forced && decision == FP2_RADAR_RETIRE_TIMEOUT && reference && track->reference_class == 1) {
            const uint8_t zone = first_zone(room->zones, room->zone_count, room->placement,
                                            track->state[0], track->state[1]);
            if (zone != 0) {
                ++pool->timeout_departures[zone];
            }
        }
    }
    recycle_track(pool, index, room);
    return true;
}


void fp2_radar_refresh_track_zones(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                                   uint16_t initial_window) {
    const uint32_t placement = room->placement;
    for (size_t i = 0; i < pool->active_count; ++i) {
        const Fp2RadarTrackLifecycle *track = &pool->active[i];
        if (!track_active(track) || !track->counted) {
            continue;
        }
        Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
        const float *state = track_mask_bit(room->room_mask, placement, track->state, true) ?
                             track->last_room_state : track->state;
        const uint8_t zone = first_zone(room->zones, room->zone_count, placement, state[0], state[1]);
        const uint8_t previous = estimate->population_zone;
        const uint32_t zone_bit = 1u << zone;
        if (!(estimate->population_zones & zone_bit)) {
            estimate->population_zones |= zone_bit;
            ++pool->zone_population[zone];
        }
        const uint32_t previous_bit = 1u << previous;
        if (previous != zone && (estimate->population_zones & previous_bit)) {
            estimate->population_zones &= ~previous_bit;
            if (pool->zone_population[previous] != 0) {
                --pool->zone_population[previous];
            }
        }
        estimate->population_zone = zone;
    }

    const bool reference = track_mask_configured(room->timeout_mask);
    for (size_t i = 0; i < pool->active_count; ++i) {
        Fp2RadarTrackLifecycle *track = &pool->active[i];
        Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
        if (track_active(track) && track->counted && pool->zone_population[estimate->population_zone] == 0) {
            if (estimate->zone_changes != 0) {
                estimate->zone_changes = 0;
                estimate->history.windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1] = initial_window;
            }
            if (reference && track->confirmed) {
                track->reference_class = 2;
            }
        }
    }
}

Fp2RadarTrackRetirement fp2_radar_step_track_retention(
    Fp2RadarTrackLifecycle *track, Fp2RadarTrackEstimate *estimate,
    const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackRetentionConfig *config,
    const uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS], Fp2RadarTrackRetirement decision) {
    const uint32_t placement = room->placement;
    const bool masked = track_mask_bit(room->room_mask, placement, track->state, true);
    const float *position = masked ? track->last_room_state : track->state;
    track->zone = first_zone(room->zones, room->zone_count, placement, position[0], position[1]);
    Fp2RadarTrackZoneRetention zone = {0};
    if (track->zone > 0 && track->zone <= FP2_RADAR_MAX_ZONES) {
        zone = config->zones[track->zone];
    }
    const unsigned zone_window = zone.type == 3 ? 2 : zone.type == 2 ? 1 : 0;
    if (track->counted && track->confirmed && decision == FP2_RADAR_RETIRE_TIMEOUT) {
        if (track->zone != 0) {
            const bool reference = track_mask_configured(room->timeout_mask);
            const bool reference_track = track->reference_class == 1;
            const uint8_t origin_zone = first_zone(room->zones, room->zone_count, placement,
                                                   track->origin_x, track->origin_y);
            const uint16_t thresholds[] = {config->base_missed_permille, room->minimum_missed_permille,
                                            config->long_missed_permille, config->longest_missed_permille};
            const unsigned window = zone_window + reference;
            if ((zone.type == 3 && zone.detail == 39 && origin_zone != track->zone &&
                 (!reference || reference_track)) ||
                ((estimate->zone_changes || (reference && reference_track))
                     ? rates[window] < thresholds[window]
                     : rates[4] < thresholds[0])) {
                decision = FP2_RADAR_KEEP_TRACK;
            }
        }
        if (decision == FP2_RADAR_RETIRE_TIMEOUT && track_mask_configured(room->fallback_mask) &&
            rates[1] < room->minimum_missed_permille &&
            (track_mask_bit(room->fallback_mask, placement, track->state, true) ||
             track_mask_bit(room->fallback_mask, placement, track->last_room_state, true)) &&
            (first_zone(room->zones, room->zone_count, placement, track->state[0], track->state[1]) == 0 ||
             (masked && track->zone == 0))) {
            decision = FP2_RADAR_KEEP_TRACK;
        }
    }

    estimate->grid_cell = (uint8_t)track_grid_cell(track->state[0], track->state[1]);
    const float *previous = estimate->alternate_state;
    const bool previous_masked = track_mask_bit(room->room_mask, placement, previous, true);
    if (!previous_masked &&
        first_zone(room->zones, room->zone_count, placement, previous[0], previous[1]) != track->zone) {
        estimate->persistence = 100;
        track->missed_passes = 0;
        ++estimate->zone_changes;
    }

    if (track_grid_cell(previous[0], previous[1]) == estimate->grid_cell || previous_masked) {
        if (++estimate->cell_passes % 4000 != 0) {
            return decision;
        }
    } else {
        ++estimate->cell_changes;
        if (estimate->persistence < 100) {
            estimate->persistence += 10;
        }
        if (track->reference_class != 1) {
            const uint16_t limit = config->maximum_windows[zone_window];
            uint16_t *window = &estimate->history.windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1];
            const float growth = config->fast_window_growth_with_room_mask &&
                                 track_mask_configured(room->room_mask) ? 0.5f : 0.1f;
            const float grown = (float)*window + growth * (float)estimate->reference_window;
            *window = grown > limit ? limit : (uint16_t)grown;
        }
        estimate->cell_passes = 0;
    }
    track->missed_run = 0;
    track->longest_miss = 0;
    track->observed_passes = 0;
    track->peak_dynamic_support = 0;
    track->peak_static_support = 0;
    return decision;
}

static bool reassign_duplicate_track(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycle *track,
                                      const Fp2RadarTrackLifecycleConfig *room) {
    const bool reference = track_mask_configured(room->timeout_mask);
    if (reference && track->reference_class == 1) {
        return false;
    }
    const bool startup = pool->lifecycle.startup_hold != 0;
    const float dx = track->state[0] - track->origin_x;
    const float dy = track->state[1] - track->origin_y;
    if ((double)(dy * dy + dx * dx) <= 0.09 &&
        !track_near_another(pool->active, pool->active_count, track->slot, track->state, 1.0f, startup)) {
        return false;
    }

    const Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    const uint32_t placement = room->placement;
    const bool origin_zoned = first_zone(room->zones, room->zone_count, placement,
                                         track->origin_x, track->origin_y) != 0;
    Fp2RadarTrackLifecycle *recipient = NULL;
    float best = FLT_MAX;
    for (size_t i = 0; i < pool->active_count; ++i) {
        Fp2RadarTrackLifecycle *other = &pool->active[i];
        const Fp2RadarTrackEstimate *old = &pool->estimates[other->slot];
        if (other == track || other->status >= 254 || !other->counted || !other->confirmed ||
            !(estimate->support_snr >= old->support_snr) || old->point_support > estimate->point_support ||
            (!origin_zoned &&
             first_zone(room->zones, room->zone_count, placement, other->state[0], other->state[1]) != 0)) {
            continue;
        }

        const uint32_t missed = old->previous_missed_passes;
        float margin = 2.0f;
        if (missed == 0) {
            if (!track_near_another(pool->active, pool->active_count, other->slot, other->state, 0.5f, startup)) {
                continue;
            }
            margin = 1.5f;
        } else if (missed <= room->confirmation_age) {
            margin = (float)((reference ? 1.0 : 0.5) + 0.15 * (double)(float)missed);
        }
        const float origin_dx = other->state[0] - track->origin_x;
        const float origin_dy = other->state[1] - track->origin_y;
        const float origin_distance = origin_dy * origin_dy + origin_dx * origin_dx;
        if (!(fabsf(origin_dx) < margin && fabsf(origin_dy) < margin && origin_distance < best)) {
            continue;
        }
        // A closer origin narrows the search even if this track fails the current-position check.
        best = origin_distance;
        const float *other_state = old->tag == FP2_RADAR_TRACK_TAG_SAVED_STATE ? old->saved_state : other->state;
        const float current_dx = other_state[0] - track->state[0];
        const float current_dy = other_state[1] - track->state[1];
        const float current_distance = current_dy * current_dy + current_dx * current_dx;
        if (current_distance >= 1.0f || (origin_distance <= 1.0f && current_distance <= 1.0f)) {
            recipient = other;
        }
    }
    if (recipient && track->movement_passes > 3) {
        Fp2RadarTrackEstimate *old = &pool->estimates[recipient->slot];
        old->tag = UINT8_MAX;
        old->saved_tag_passes = 0;
        old->snr = estimate->snr;
        memcpy(recipient->state, track->state, sizeof(recipient->state));
        memcpy(old->filter.state, estimate->filter.state, sizeof(old->filter.state));
    }
    return recipient != NULL;
}

Fp2RadarTrackRetirement fp2_radar_step_late_lifecycle(
    Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room,
    Fp2RadarTrackRetirement decision) {
    Fp2RadarTrackLifecycle *track = &pool->active[index];
    if (decision == FP2_RADAR_KEEP_TRACK && track->age <= room->confirmation_age &&
        track_active(track) && track->counted && !track->confirmed &&
        counted_tracks(pool->active, pool->active_count, false) >= 2 &&
        reassign_duplicate_track(pool, track, room)) {
        decision = FP2_RADAR_RETIRE_REASSOCIATED;
    }
    return fp2_radar_track_fallback_timeout(track, room, decision);
}

void fp2_radar_commit_track_pass(Fp2RadarTrackPool *pool, size_t index, bool motion_guard,
                                  Fp2RadarTrackRetirement decision) {
    const Fp2RadarTrackLifecycle *track = &pool->active[index];
    Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    memcpy(pool->previous_reported_zone_counts, pool->reported_zone_counts, sizeof(pool->reported_zone_counts));
    if (!motion_guard) {
        estimate->previous_point_support = estimate->point_support;
    }
    estimate->previous_missed_passes = track->missed_passes;
    if (track->missed_passes) {
        memcpy(estimate->previous_state, track->state, sizeof(estimate->previous_state));
    }
    memcpy(estimate->alternate_state, track->state, sizeof(estimate->alternate_state));
    estimate->retirement_reason = (uint8_t)decision;
}
