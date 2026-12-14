#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

static int association_zone(const Fp2RadarTrackLifecycle *track,
                            const Fp2RadarTrackLifecycleConfig *room, uint32_t same_zone_gate) {
    const float *state = track_mask_bit(room->room_mask, room->placement, track->state, true) ?
                         track->last_room_state : track->state;
    const uint8_t zone = first_zone(room->zones, room->zone_count, room->placement, state[0], state[1]);
    return zone > 0 && zone < 32 && (same_zone_gate & (UINT32_C(1) << zone)) ? zone : -1;
}

static bool unrestricted_association(const Fp2RadarTrackLifecycle *track, unsigned confirmation_age,
                                      bool startup, bool reference) {
    return startup || track->age > confirmation_age || track->confirmed ||
           (reference && track->reference_class == 1);
}


bool fp2_radar_associate_tracks(Fp2RadarTrackPool *pool, const Fp2RadarMotionModel *model,
                                const Fp2RadarPreparedPoint *points, const Fp2RadarPointPass *pass,
                                const Fp2RadarTrackLifecycleConfig *room,
                                const Fp2RadarFrameAssociationConfig *config,
                                Fp2RadarFrameAssociation *result) {
    const size_t moving = pass->dynamic_count;
    const size_t stationary = pass->static_count;
    if (moving > FP2_RADAR_FRAME_POINTS || stationary > FP2_RADAR_FRAME_POINTS - moving) {
        return false;
    }
    const size_t count = moving + stationary;
    const bool reference = track_mask_configured(room->timeout_mask);
    result->startup_cleared_slot = update_reference_mask(pool, room, reference, config->timeout_region_margin);
    const bool startup = pool->lifecycle.startup_hold != 0;
    Fp2RadarTrackLifecycle *const tracks = pool->active;
    const size_t active = pool->active_count;
    fp2_radar_group_points(points, count, room->placement, &result->groups);

    for (size_t i = 0; i < count; ++i) {
        result->points[i] = (Fp2RadarPointAssociation){
            .score = 36.0f, .distance_squared = FLT_MAX, .owner = points[i].classification,
        };
    }

    for (size_t i = 0; i < active; ++i) {
        const uint8_t slot = tracks[i].slot;
        Fp2RadarTrackEstimate *estimate = &pool->estimates[slot];
        Fp2RadarPrediction *prediction = &result->track[slot];
        fp2_radar_predict(model, tracks[i].state, &estimate->filter.covariance, prediction);
        fp2_radar_invert_innovation(&prediction->innovation_covariance, &result->inverse[slot]);
        memcpy(estimate->filter.state, prediction->state, sizeof(prediction->state));
        if (tracks[i].dynamic_support != 0
        ) {
            estimate->filter.covariance = prediction->covariance;
            estimate->innovation_covariance = prediction->innovation_covariance;
        } else {
            prediction->covariance = estimate->filter.covariance;
            prediction->innovation_covariance = estimate->innovation_covariance;
        }
        result->accepted[slot] = 0;
    }
    if (count == 0) {
        return true;
    }

    for (size_t i = 0; i < active; ++i) {
        const Fp2RadarTrackLifecycle *track = &tracks[i];
        const uint8_t slot = track->slot;
        const Fp2RadarTrackEstimate *estimate = &pool->estimates[slot];
        const Fp2RadarPrediction *prediction = &result->track[slot];
        const float x = prediction->state[0];
        const float y = prediction->state[1];
        const Fp2RadarAssociationTrack association = {
            .predicted_range = sqrtf(y * y + x * x),
            .radius = config->radius, .reserve_radius = config->reserve_radius,
            .nearest_group = fp2_radar_nearest_group(points, count, room->placement, &result->groups,
                                                    config->radius, x, y),
            .gate_zone = association_zone(track, room, config->same_zone_gate),
            .id = estimate->id, .tag = estimate->tag, .tags_points = track->confirmed,
            .can_replace = estimate->point_support != 0,
            .near_other_track = track_near_another(tracks, active, slot, track->state, 1.0f, startup),
            .can_replace_near_other_track = track->counted,
            .keep_closer_owner = estimate->stationary_passes != 0,
        };
        const bool can_compete = unrestricted_association(track, room->confirmation_age, startup, reference);
        for (size_t j = 0; j < count; ++j) {
            const Fp2RadarCartesianPoint *point = &points[j].cartesian;
            const float xy[D] = {point->x, point->y};
            const bool excluded = !can_compete && track_near_another(tracks, active, slot, xy, 1.0f, startup);
            result->accepted[slot] += fp2_radar_associate_candidate(
                prediction, &result->inverse[slot], &association, &points[j], result->groups.point[j],
                j >= moving, excluded, &result->points[j]);
        }
    }

    for (size_t i = 0; i < active; ++i) {
        const uint8_t slot = tracks[i].slot;
        if (result->accepted[slot] != 0) {
            continue;
        }
        const Fp2RadarTrackEstimate *estimate = &pool->estimates[slot];
        Fp2RadarPrediction alternate;
        memcpy(alternate.state, estimate->alternate_state, sizeof(alternate.state));
        const float *state = result->track[slot].state;
        const bool widen = fp2_radar_track_occluded(tracks, active, slot, state[0], state[1], 0.5f, false) &&
                           !track_near_another(tracks, active, slot, state, 2.0f, startup);
        const float radius = widen ? 1.5f * config->fallback_radius : config->fallback_radius;
        const Fp2RadarAssociationTrack association = {
            .radius = radius, .id = estimate->id, .tag = estimate->tag,
            .nearest_group = fp2_radar_nearest_group(points, count, room->placement, &result->groups,
                                                    radius, alternate.state[0], alternate.state[1]),
        };
        for (size_t j = 0; j < count; ++j) {
            result->accepted[slot] += fp2_radar_associate_fallback(
                &alternate, &result->inverse[slot], &association, &points[j], result->groups.point[j],
                room->placement, room->fallback_mask, &result->points[j]);
        }
    }

    for (size_t i = 0; i < active; ++i) {
        Fp2RadarTrackLifecycle *track = &tracks[i];
        const uint8_t slot = track->slot;
        Fp2RadarTrackEstimate *estimate = &pool->estimates[slot];
        Fp2RadarPrediction *prediction = &result->track[slot];
        Fp2RadarAssociationTrack association = {
            .radius = config->radius, .id = estimate->id, .tag = estimate->tag,
            .tags_points = track->confirmed, .keep_closer_owner = estimate->stationary_passes != 0,
        };
        if (!fp2_radar_prefer_saved_state(prediction, estimate->saved_state, &result->inverse[slot],
                                         &association, points, result->points, count)) {
            continue;
        }
        estimate->tag = 254;
        memcpy(prediction->state, estimate->saved_state, sizeof(prediction->state));
        memcpy(estimate->filter.state, prediction->state, sizeof(prediction->state));
        memcpy(track->state, prediction->state, sizeof(prediction->state));
        result->accepted[slot] = 0;
        association.nearest_group = fp2_radar_nearest_group(points, count, room->placement, &result->groups,
                                                           config->radius, prediction->state[0],
                                                           prediction->state[1]);
        const bool can_compete = unrestricted_association(track, room->confirmation_age, startup, reference);
        for (size_t j = 0; j < count; ++j) {
            result->accepted[slot] += fp2_radar_reassign_saved_candidate(
                prediction, &result->inverse[slot], &association, &points[j], result->groups.point[j],
                j >= moving, can_compete, &result->points[j]);
        }
    }
    return true;
}

static void grow_track_seed(Fp2RadarTrackSeed *seed, const Fp2RadarPreparedPoint *points,
                            const Fp2RadarPointAssociation *assignments, size_t first,
                            size_t dynamic, size_t total, float radius) {
    const Fp2RadarCartesianPoint *point = &points[first].cartesian;
    float sum[D] = {point->x, point->y, point->vx, point->vy};
    memcpy(seed->state, sum, sizeof(sum));
    float height_sum = point->z;
    float height = point->z;
    uint16_t count = 1;
    seed->point_indices[0] = (uint16_t)first;
    seed->snr = points[first].polar.snr;
    seed->dynamic_count = 1;
    const float limit = radius * radius;
    for (size_t i = first + 1; i < total; ++i) {
        point = &points[i].cartesian;
        const float dx = seed->state[0] - point->x;
        const float dy = seed->state[1] - point->y;
        const float dz = height - point->z;
        const float distance = (dy * dy + dx * dx) + dz * dz;
        if (
            assignments[i].owner != FP2_RADAR_POINT_UNASSIGNED ||
            !(distance < limit)) {
            continue;
        }
        seed->point_indices[count++] = (uint16_t)i;
        seed->dynamic_count += i < dynamic;
        sum[0] = point->x + sum[0];
        sum[1] = point->y + sum[1];
        sum[2] = point->vx + sum[2];
        sum[3] = point->vy + sum[3];
        height_sum = point->z + height_sum;
        seed->snr = points[i].polar.snr + seed->snr;
        const float inverse_count = 1.0f / count;
        for (size_t j = 0; j < D; ++j) {
            seed->state[j] = inverse_count * sum[j];
        }
        height = height_sum / count;
    }
    seed->static_count = count - seed->dynamic_count;
}

bool fp2_radar_select_track_seed(
    const Fp2RadarPreparedPoint *points, const Fp2RadarPointAssociation *assignments,
    const Fp2RadarPointPass *pass, const Fp2RadarTrackLifecycle *tracks, size_t count,
    const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackBirthConfig *config,
    bool free_slot, uint8_t startup_hold, uint8_t *cooldown, Fp2RadarTrackSeed *result
) {
    if (!free_slot || (!config->bypass_motion_guard && config->motion_guard)) {
        return false;
    }
    if (*cooldown != 0) {
        --*cooldown;
        return false;
    }
    const size_t dynamic = pass->dynamic_count;
    const size_t stationary = pass->static_count;
    if (dynamic == 0 ||
        stationary == 0 ||
        dynamic > FP2_RADAR_FRAME_POINTS ||
        stationary > FP2_RADAR_FRAME_POINTS - dynamic) {
        return false;
    }

    const bool occupied = counted_tracks(tracks, count, false) != 0;
    const bool reference = track_mask_configured(room->timeout_mask);
    bool selected = false;
    float selected_range = pass->birth_range_reference;
    size_t selected_count = 0;
    for (size_t first = 0; first < dynamic; ++first) {
        if (
            assignments[first].owner != FP2_RADAR_POINT_UNASSIGNED
        ) {
            continue;
        }
        Fp2RadarTrackSeed candidate = {0};
        grow_track_seed(&candidate, points, assignments, first, dynamic, dynamic + stationary,
                        config->cluster_radius);
        const float x = candidate.state[0];
        const float y = candidate.state[1];
        const bool strong_support = occupied && !(fabsf(x) > 2.0f) && !(fabsf(y) > 7.0f) &&
            !track_mask_bit(room->fallback_mask, room->placement, candidate.state, true) &&
            !track_mask_bit(room->timeout_mask, room->placement, candidate.state, false);
        const uint16_t moving_minimum = strong_support ? config->occupied_room_dynamic : config->minimum_dynamic;
        const uint16_t static_minimum = strong_support ? config->occupied_room_static : config->minimum_static;
        bool eligible = candidate.dynamic_count >= moving_minimum && candidate.static_count >= static_minimum;
        const bool priority = reference && near_timeout_region(room, candidate.state, config->timeout_region_margin);
        float candidate_range = selected_range;
        bool nearer = false;
        if (selected) {
            candidate_range = sqrtf(x * x + y * y);
            nearer = !(candidate_range > selected_range);
            eligible &= nearer;
        }
        if (eligible && (nearer || priority)) {
            selected_count = 0;
        }
        const size_t support = candidate.dynamic_count + candidate.static_count;
        if (!eligible || support <= selected_count ||
            track_near_another(tracks, count, UINT8_MAX, candidate.state,
                              1.0f,
                              startup_hold)) {
            continue;
        }

        candidate.counted = config->bypass_motion_guard || !occupied ||
                            !fp2_radar_track_occluded(tracks, count, UINT8_MAX, x, y, 0.5f, true);
        *result = candidate;
        selected = true;
        selected_range = candidate_range;
        selected_count = support;
        if (nearer || priority) {
            break;
        }
    }
    return selected;
}


void fp2_radar_init_track_pool(Fp2RadarTrackPool *pool) {
    memset(pool, 0, sizeof(*pool));
    pool->free_count = FP2_RADAR_TRACK_SLOTS;
    pool->next_id = 1;
    pool->lifecycle.startup_hold = UINT8_MAX;
    for (uint8_t slot = 0; slot < FP2_RADAR_TRACK_SLOTS; ++slot) {
        pool->free_slots[slot] = slot;
        pool->estimates[slot].retained_track = -1;
    }
}

static uint8_t unused_track_id(const Fp2RadarTrackPool *pool, uint8_t previous) {
    const unsigned maximum = 240;
    uint8_t id = previous >= maximum ? 1 : previous + 1;
    for (size_t i = 0; i < pool->active_count;) {
        if (id == pool->estimates[pool->active[i].slot].id) {
            id = id == maximum ? 1 : id + 1;
            i = 0;
        } else {
            ++i;
        }
    }
    return id;
}

static float track_atan(float x) {
    // The radar's bearing routine evaluates the reduced polynomial in binary32.
    static const float high[] = {
        0x1.dac670p-2f, 0x1.921fb4p-1f, 0x1.f730bcp-1f, 0x1.921fb4p+0f,
    };
    static const float low[] = {
        0x1.586ed2p-28f, 0x1.4442d0p-25f, 0x1.281f68p-25f, 0x1.4442d0p-24f,
    };
    const float magnitude = fabsf(x);
    if (magnitude < 0x1p-12f) {
        return x;
    }
    if (magnitude >= 0x1p26f) {
        return copysignf(high[3] + low[3], x);
    }

    int interval = -1;
    float reduced = x;
    if (magnitude >= 0.4375f) {
        if (magnitude < 0.6875f) {
            interval = 0;
            reduced = (magnitude + magnitude - 1.0f) / (2.0f + magnitude);
        } else if (magnitude < 1.1875f) {
            interval = 1;
            reduced = (magnitude - 1.0f) / (1.0f + magnitude);
        } else if (magnitude < 2.4375f) {
            interval = 2;
            reduced = (magnitude - 1.5f) / (1.0f + 1.5f * magnitude);
        } else {
            interval = 3;
            reduced = -1.0f / magnitude;
        }
    }
    const float square = reduced * reduced;
    const float fourth = square * square;
    const float even = square * (0x1.555552p-2f + fourth * (0x1.23ea1ap-3f + fourth * 0x1.f9584ap-5f));
    const float odd = fourth * (-0x1.999530p-3f - fourth * 0x1.b4248ep-4f);
    const float correction = reduced * (odd + even);
    if (interval < 0) {
        return reduced - correction;
    }
    return copysignf(high[interval] - ((correction - low[interval]) - reduced), x);
}

static float track_bearing(float numerator, float denominator) {
    const float pi = 0x1.921fb6p+1f;
    const float half_pi = 0x1.921fb6p+0f;
    const float pi_low = -0x1.777a5cp-24f;
    if (isnan(numerator) || isnan(denominator)) {
        return numerator + denominator;
    }
    if (denominator == 1.0f) {
        return track_atan(numerator);
    }
    const bool left = signbit(denominator);
    if (numerator == 0.0f) {
        return left ? copysignf(pi, numerator) : numerator;
    }
    if (isinf(denominator)) {
        const float angle = isinf(numerator) ? (left ? 0x1.2d97c8p+1f : 0x1.921fb6p-1f) :
                            (left ? pi : 0.0f);
        return copysignf(angle, numerator);
    }
    if (denominator == 0.0f || isinf(numerator)) {
        return copysignf(half_pi, numerator);
    }

    const float numerator_abs = fabsf(numerator);
    const float denominator_abs = fabsf(denominator);
    int32_t numerator_bits;
    int32_t denominator_bits;
    memcpy(&numerator_bits, &numerator_abs, sizeof(numerator_bits));
    memcpy(&denominator_bits, &denominator_abs, sizeof(denominator_bits));
    const int32_t difference = numerator_bits - denominator_bits;
    if (difference >= (27 << 23)) {
        return copysignf(half_pi, numerator);
    }
    const float angle = left && difference < -(26 << 23) ? 0.0f :
                        track_atan(numerator_abs / denominator_abs);
    return copysignf(left ? pi - (angle - pi_low) : angle, numerator);
}

static void rank_birth_points(const Fp2RadarPreparedPoint *points, Fp2RadarTrackSeed *seed) {
    float distances[FP2_RADAR_FRAME_POINTS];
    const size_t count = (size_t)seed->dynamic_count + seed->static_count;
    for (size_t i = 0; i < count; ++i) {
        const uint16_t index = seed->point_indices[i];
        const Fp2RadarCartesianPoint *point = &points[index].cartesian;
        const float dx = seed->state[0] - point->x;
        const float dy = seed->state[1] - point->y;
        const float distance = dx * dx + dy * dy;
        size_t position = i;
        while (position > 0 && distance < distances[position - 1]) {
            distances[position] = distances[position - 1];
            seed->point_indices[position] = seed->point_indices[position - 1];
            --position;
        }
        distances[position] = distance;
        seed->point_indices[position] = index;
    }
}

static int8_t find_retained_track(const Fp2RadarTrackPool *pool, float x, float y) {
    int8_t selected = -1;
    uint32_t longest = 0;
    for (uint8_t i = 0; i < FP2_RADAR_TRACK_SLOTS; ++i) {
        const Fp2RadarRetainedTrack *saved = &pool->retained_tracks[i];
        const float dx = x - saved->x;
        const float dy = y - saved->y;
        if (saved->active && dy * dy + dx * dx < 1.0f && saved->remaining >= longest) {
            selected = (int8_t)i;
            longest = saved->remaining;
        }
    }
    return selected;
}

static void release_retained_track(Fp2RadarTrackPool *pool, Fp2RadarTrackEstimate *estimate) {
    const int8_t index = estimate->retained_track;
    if (index >= 0 && pool->retained_tracks[index].active) {
        pool->retained_tracks[index].active = false;
        if (pool->retained_count != 0) {
            --pool->retained_count;
        }
        estimate->retained_track = -1;
    }
}

static uint32_t track_grid_cell(float x, float y) {
    const int32_t column = truncate_to_i32(floor(((double)x + 4.0) * 2.0));
    const int32_t row = truncate_to_i32(floor((double)(y + y)));
    return (uint32_t)column + (uint32_t)row * COLUMNS;
}

bool fp2_radar_allocate_track(Fp2RadarTrackPool *pool, Fp2RadarTrackSeed *seed,
                               const Fp2RadarPreparedPoint *points,
                               const Fp2RadarMatrix *initial_covariance,
                               const Fp2RadarTrackLifecycleConfig *room, float timeout_region_margin,
                               const uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1],
                               uint8_t *slot) {
    if (pool->free_count == 0 || (size_t)seed->dynamic_count + seed->static_count > FP2_RADAR_FRAME_POINTS) {
        return false;
    }
    *slot = pool->free_slots[0];
    --pool->free_count;
    memmove(pool->free_slots, pool->free_slots + 1, pool->free_count);
    Fp2RadarTrackEstimate *estimate = &pool->estimates[*slot];
    const uint8_t id = pool->next_id == 0 ? 1 : pool->next_id;
    pool->next_id = unused_track_id(pool, id);

    const float x = seed->state[0];
    const float y = seed->state[1];
    const float vx = seed->state[2];
    const float vy = seed->state[3];
    const bool reference = track_mask_configured(room->timeout_mask);
    const bool masked = track_mask_bit(room->fallback_mask, room->placement, seed->state, true);
    const bool in_reference = reference && near_timeout_region(room, seed->state, timeout_region_margin);
    const int8_t retained = find_retained_track(pool, x, y);
    const bool recently_departed = retained >= 0 && pool->retained_tracks[retained].remaining >= 23800;
    const bool counted = seed->counted || recently_departed;
    *estimate = (Fp2RadarTrackEstimate){
        .innovation_covariance = estimate->innovation_covariance,
        .snr = seed->snr, .support_snr = seed->snr,
        .range = sqrtf(x * x + y * y), .speed = sqrtf(vy * vy + vx * vx),
        .bearing = track_bearing(x + FLT_MIN, y), .position_count = masked ? 0u : 1u,
        .reference_window = in_reference && counted && !masked ? windows[1] : windows[0],
        .id = id, .tag = UINT8_MAX, .pose = retained >= 0 ? pool->retained_poses[retained].pose : 2,
        .point_support = (uint8_t)(seed->dynamic_count + seed->static_count),
        .previous_point_support = (uint8_t)(seed->dynamic_count + seed->static_count),
        .persistence = recently_departed || (in_reference && counted && !masked) ? 100 : 50,
        .zone_changes = recently_departed,
        .retained_track = retained,
        .grid_cell = (uint8_t)track_grid_cell(x, y),
    };
    memcpy(estimate->filter.state, seed->state, sizeof(seed->state));
    estimate->filter.covariance = *initial_covariance;
    memcpy(estimate->measurement, seed->state, sizeof(seed->state));
    memcpy(estimate->alternate_state, seed->state, sizeof(seed->state));
    memcpy(estimate->saved_state, seed->state, sizeof(seed->state));
    memcpy(estimate->previous_state, seed->state, sizeof(seed->state));
    memcpy(estimate->report_cache, seed->state, sizeof(seed->state));
    estimate->history.passes[0] = 0x80;
    memcpy(estimate->history.windows, windows, sizeof(uint16_t) * (FP2_RADAR_TRACK_HISTORY_WINDOWS - 1));
    estimate->history.windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1] = estimate->reference_window;

    Fp2RadarTrackLifecycle *track = &pool->active[pool->active_count++];
    *track = (Fp2RadarTrackLifecycle){
        .origin_x = x, .origin_y = y, .visibility_origin_x = x, .visibility_origin_y = y,
        .age = 1, .movement_passes = 1, .dynamic_support = seed->dynamic_count,
        .static_support = seed->static_count, .slot = *slot, .status = masked ? 255 : 252,
        .zone = in_reference && counted && !masked ? 0 :
                first_zone(room->zones, room->zone_count, room->placement, x, y),
        .reference_class = in_reference && counted && !masked,
        .occluded_passes = !seed->counted, .counted = counted, .seeded = retained >= 0,
        .confirmation_hold = track_mask_bit(room->room_mask, room->placement, seed->state, true),
    };
    memcpy(track->state, seed->state, sizeof(seed->state));
    memcpy(track->last_room_state, seed->state, sizeof(seed->state));
    estimate->population_zone = track->zone;
    if (!masked) {
        pool->lifecycle.counted_tracks += track->counted;
        pool->lifecycle.counted_reference_tracks += reference && track->counted;
        if (pool->lifecycle.startup_hold &&
            counted_tracks(pool->active, pool->active_count, reference) == 0) {
            if (reference && !in_reference) {
                pool->lifecycle.startup_hold = 2;
            } else if (track->counted) {
                pool->lifecycle.startup_hold = 1;
            }
        }
    }
    rank_birth_points(points, seed);
    return true;
}

bool fp2_radar_birth_track(Fp2RadarTrackPool *pool, const Fp2RadarPreparedPoint *points,
                            const Fp2RadarPointAssociation *assignments, const Fp2RadarPointPass *pass,
                            const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackBirthConfig *config,
                            const Fp2RadarMatrix *initial_covariance,
                            const uint16_t windows[FP2_RADAR_TRACK_HISTORY_WINDOWS - 1],
                            Fp2RadarTrackSeed *seed, uint8_t *slot) {
    return fp2_radar_select_track_seed(points, assignments, pass, pool->active, pool->active_count,
                                        room, config, pool->free_count != 0, pool->lifecycle.startup_hold,
                                        &pool->birth_cooldown, seed
    ) &&
           fp2_radar_allocate_track(pool, seed, points, initial_covariance, room,
                                    config->timeout_region_margin, windows, slot);
}
