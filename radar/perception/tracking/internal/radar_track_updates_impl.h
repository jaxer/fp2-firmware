#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

bool fp2_radar_correct(const Fp2RadarMotionModel *model, const Fp2RadarPrediction *predicted,
                       const Fp2RadarMatrix *innovation_inverse, const float measurement[D],
                       unsigned supporting_points, uint32_t missed_passes, Fp2RadarCorrection *track) {
    track->covariance = predicted->covariance;
    if (supporting_points < 2 || missed_passes > 5) {
        return false;
    }

    const float *const prior = predicted->covariance.values;
    const float *const observation = model->observation.values;
    float *const gain = track->gain.values;
    float cross_covariance[D * D];
    matrix_product(prior, observation, D, true, cross_covariance);
    matrix_product(cross_covariance, innovation_inverse->values, D, false, gain);

    float residual[D], observed_residual[D], state_delta[D];
    for (size_t row = 0; row < D; ++row) {
        residual[row] = measurement[row] - predicted->state[row];
    }
    matrix_product(observation, residual, 1, false, observed_residual);
    matrix_product(gain, observed_residual, 1, false, state_delta);
    const float blend = 0x1.fffebp-1f;
    for (size_t row = 0; row < D; ++row) {
        const float corrected = predicted->state[row] + state_delta[row];
        track->state[row] = blend * corrected + (1.0f - blend) * track->state[row];
    }

    float observed_gain[D * D], identity_minus[D * D], identity_plus[D * D];
    matrix_product(gain, observation, D, false, observed_gain);
    for (size_t cell = 0; cell < D * D; ++cell) {
        const float identity = identity_matrix.values[cell];
        identity_minus[cell] = identity - observed_gain[cell];
        identity_plus[cell] = observed_gain[cell] + identity;
    }
    // The signs and product order of the two covariance terms fix the rounding.
    float product[D * D], propagated[D * D], measurement_noise[D * D];
    matrix_product(identity_minus, prior, D, false, product);
    matrix_product(product, identity_plus, D, true, propagated);
    matrix_product(gain, model->measurement_noise.values, D, false, product);
    matrix_product(product, gain, D, true, measurement_noise);
    for (size_t cell = 0; cell < D * D; ++cell) {
        track->covariance.values[cell] = propagated[cell] - measurement_noise[cell];
    }
    return true;
}

static bool stored_track_stationary(const Fp2RadarTrackEstimate *estimate, float radius) {
    if (estimate->position_count < 10) {
        return false;
    }
    float positions[10][2];
    for (size_t i = 0; i < 10; ++i) {
        positions[i][0] = estimate->positions[i][0];
        positions[i][1] = estimate->positions[i][1];
    }
    return fp2_radar_track_stationary((const float (*)[2])positions, estimate->position_count, radius);
}

void fp2_radar_refresh_track_reference(Fp2RadarTrackPool *pool, size_t index,
                                       const Fp2RadarTrackLifecycleConfig *room, float margin, bool nearby) {
    const Fp2RadarTrackLifecycle *track = &pool->active[index];
    if (!pool->person_tracks || pool->lifecycle.startup_hold || !track_counted(track)) {
        return;
    }
    Fp2RadarPersonTrack *person = &pool->person_tracks[track->slot];
    const Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    const bool stationary = stored_track_stationary(estimate, 0.5f);
    bool reference_nearby = false;
    bool anchor_present = false;
    for (size_t i = 0; i < FP2_RADAR_TRACK_SLOTS; ++i) {
        const Fp2RadarRetainedTrack *saved = &pool->retained_tracks[i];
        if (saved->active) {
            const float dx = track->state[0] - saved->x;
            const float dy = track->state[1] - saved->y;
            reference_nearby |= dy * dy + dx * dx < 1.0f;
            anchor_present |= (double)(person->reference_center.x - saved->x) < 0.000001 &&
                              (double)(person->reference_center.y - saved->y) < 0.000001;
        }
    }
    person->reference_saved &= anchor_present;
    if (nearby && stationary && !person->reference_saved && !reference_nearby &&
        estimate->persistence >= 80 && save_track_reference(pool, track, room, margin)) {
        person->reference_saved = true;
        person->reference_center = (Fp2RadarPersonCenter){track->state[0], track->state[1]};
        save_reference_pose(pool, track);
    }
    if (!stationary && !nearby && person->reference_saved) {
        const float dx = track->state[0] - person->reference_center.x;
        const float dy = track->state[1] - person->reference_center.y;
        if (dy * dy + dx * dx > 1.0f) {
            person->reference_saved = false;
        }
    }
}

Fp2RadarTrackRetirement fp2_radar_step_stationary_lifecycle(
    Fp2RadarTrackPool *pool, size_t index, const Fp2RadarTrackLifecycleConfig *room,
    const Fp2RadarTrackRetentionConfig *config, const Fp2RadarPreparedPoint *points,
    const Fp2RadarPointPass *pass, Fp2RadarPointHistory *history, Fp2RadarTrackRetirement decision) {
    const Fp2RadarTrackLifecycle *track = &pool->active[index];
    if (!track->counted || !track->confirmed ||
        (track->zone > 0 && track->zone <= FP2_RADAR_MAX_ZONES && config->zones[track->zone].detail == 39)) {
        return decision;
    }

    Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    const float x = track->state[0];
    const float y = track->state[1];
    const float min_x = room->placement == 2 ? -3.0f : -4.0f;
    const float max_x = room->placement == 3 ? 3.0f : 4.0f;
    const float max_y = room->placement == 2 || room->placement == 3 ? 7.0f : 10.0f;
    const bool inside = x > min_x && x < max_x && y > 0.0f && y < max_y;
    const uint8_t cell = (uint8_t)track_grid_cell(x, y);
    const uint32_t timeout = config->stationary_timeout;
    if (!stored_track_stationary(estimate, 0.15f)) {
        estimate->stationary_retirement_passes = 0;
        estimate->stationary_dynamic = 0;
        estimate->stationary_static = 0;
        estimate->stationary_strength = 0;
    } else {
        const uint32_t stationary = ++estimate->stationary_retirement_passes;
        if (inside && stationary > 400 && stationary < timeout - 400u) {
            uint32_t strength = 0;
            uint8_t counts[2] = {0, 0};
            const size_t count = (size_t)pass->dynamic_count + pass->static_count;
            for (size_t i = 0; i < count; ++i) {
                const Fp2RadarCartesianPoint *point = &points[i].cartesian;
                if ((uint8_t)track_grid_cell(point->x, point->y) == cell) {
                    ++counts[i >= pass->dynamic_count];
                    strength = truncate_to_u32(points[i].polar.snr + (float)strength);
                }
            }
            if (counts[0] > estimate->stationary_dynamic) {
                estimate->stationary_dynamic = counts[0];
            }
            if (counts[1] > estimate->stationary_static) {
                estimate->stationary_static = counts[1];
            }
            if (strength > estimate->stationary_strength) {
                estimate->stationary_strength = (uint16_t)strength;
            }
        }
    }
    if (estimate->stationary_retirement_passes < timeout) {
        return decision;
    }
    if (inside && !track_near_another(pool->active, pool->active_count, track->slot, track->state, 1.0f,
                                      pool->lifecycle.startup_hold)) {
        Fp2RadarBackgroundCell *background = &history->background[cell];
        const unsigned old_dynamic = background->counts >> 4;
        const unsigned old_stationary = background->counts & 15u;
        const unsigned dynamic = old_dynamic == 15 ? 15 : (uint8_t)(old_dynamic + estimate->stationary_dynamic);
        const unsigned stationary = old_stationary == 15 ? 15 : (uint8_t)(old_stationary + estimate->stationary_static);
        background->counts = (uint8_t)(((dynamic < 15 ? dynamic : 15) << 4) |
                                       (stationary < 15 ? stationary : 15));
        background->strength += estimate->stationary_strength;
        memcpy(history->reference, history->background, sizeof(history->reference));
    }
    return FP2_RADAR_RETIRE_STATIONARY;
}

static void emit_track_events(Fp2RadarEmitTrackEvent emit, void *context, const Fp2RadarTrackDeparture *events) {
    if (emit) {
        for (size_t i = 0; i < events->motion_count; ++i) {
            emit(context, FP2_RADAR_TRACK_EVENT_MOTION, events->motion[i]);
        }
        if (events->empty_report) {
            emit(context, FP2_RADAR_TRACK_EVENT_EMPTY_REPORT, 0);
        }
    }
}

void fp2_radar_retire_false_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                                   const Fp2RadarTrackDepartureConfig *config, Fp2RadarPointHistory *history,
                                   Fp2RadarEmitTrackEvent emit, void *context) {
    if (!pool->person_tracks || !pool->classify_person) {
        return;
    }
    for (size_t slot = 0; slot < FP2_RADAR_TRACK_SLOTS; ++slot) {
        Fp2RadarStationaryReference *reference = &pool->stationary_references[slot];
        bool occupied = false;
        if (reference->center.y > 0.0f) {
            for (size_t i = 0; i < pool->active_count; ++i) {
                const Fp2RadarTrackLifecycle *track = &pool->active[i];
                if (!track->confirmed || !track->counted) {
                    continue;
                }
                const float dx = reference->center.x - track->state[0];
                const float dy = reference->center.y - track->state[1];
                const bool close = dy * dy + dx * dx < 0.25f;
                occupied |= close;
                if (!close || pool->person_tracks[track->slot].subtype == FP2_RADAR_PERSON_STATIONARY) {
                    if (reference->matched_slot == track->slot) {
                        reference->matching_passes = 0;
                        reference->matched_slot = -1;
                    }
                    continue;
                }
                if (reference->matched_slot == -1) {
                    reference->matched_slot = (int8_t)track->slot;
                }
                if (reference->matched_slot == track->slot && ++reference->matching_passes >= 4000) {
                    reference->matching_passes = 0;
                    reference->matched_slot = -1;
                    Fp2RadarTrackDeparture departure;
                    if (fp2_radar_retire_track(pool, i, room, config, history, FP2_RADAR_KEEP_TRACK, true,
                                                &departure)) {
                        emit_track_events(emit, context, &departure);
                        break;
                    }
                }
            }
        }
        if (!occupied) {
            *reference = (Fp2RadarStationaryReference){.matched_slot = -1};
        }
    }
}

void fp2_radar_flush_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                            const Fp2RadarTrackDepartureConfig *config,
                            Fp2RadarEmitTrackEvent emit, void *context) {
    if (pool->lifecycle.startup_hold == 0 && pool->active_count != 0) {
        const bool reference_only = track_mask_configured(room->timeout_mask);
        size_t remaining = counted_tracks(pool->active, pool->active_count, reference_only);
        bool reported_empty = false;
        for (size_t i = 0; i < pool->active_count; ++i) {
            const Fp2RadarTrackLifecycle *track = &pool->active[i];
            if (!track_counted(track) || remaining == 0) {
                continue;
            }
            Fp2RadarTrackDeparture events = {.empty_report = remaining == 1};
            track_motion(pool, track->slot, track->state, config, true, remaining, &events);
            emit_track_events(emit, context, &events);
            reported_empty |= events.empty_report;
            remaining -= !reference_only || track->reference_class != 0;
        }
        if (!reported_empty) {
            const Fp2RadarTrackLifecycle *last = &pool->active[pool->active_count - 1];
            Fp2RadarTrackDeparture events = {.empty_report = true};
            track_motion(pool, last->slot, last->state, config, true, 1, &events);
            emit_track_events(emit, context, &events);
        }
    }
    fp2_radar_reset_track_queue(pool);
    memset(pool->zone_population, 0, sizeof(pool->zone_population));
    memset(pool->timeout_departures, 0, sizeof(pool->timeout_departures));
    memset(pool->near_range_tracks, 0, sizeof(pool->near_range_tracks));
}

void fp2_radar_finish_tracks(Fp2RadarTrackPool *pool, const Fp2RadarPreparedPoint *points,
                              const Fp2RadarPointPass *pass, Fp2RadarPointHistory *history,
                              const Fp2RadarTrackLifecycleConfig *room, const Fp2RadarTrackFinishConfig *config,
                              Fp2RadarEmitTrackEvent emit, void *context) {
    fp2_radar_refresh_track_zones(pool, room, config->initial_window);
    fp2_radar_age_retained_tracks(pool);
    size_t i = 0;
    while (i < pool->active_count) {
        Fp2RadarTrackLifecycle *track = &pool->active[i];
        Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
        uint16_t rates[FP2_RADAR_TRACK_HISTORY_WINDOWS];
        bool startup_cleared;
        Fp2RadarTrackRetirement decision = step_early_lifecycle(pool->active, pool->active_count, i, room,
                                                                &pool->lifecycle, &estimate->history,
                                                                &startup_cleared, rates);
        Fp2RadarTrackDeparture events = {0};
        if (startup_cleared) {
            track_motion(pool, track->slot, track->state, &config->departure, false, 1, &events);
            emit_track_events(emit, context, &events);
        }
        decision = fp2_radar_step_track_retention(track, estimate, room, &config->retention, rates, decision);
        decision = fp2_radar_step_late_lifecycle(pool, i, room, decision);
        decision = fp2_radar_step_stationary_lifecycle(pool, i, room, &config->retention, points, pass,
                                                       history, decision);
        fp2_radar_commit_track_pass(pool, i, config->motion_guard, decision);
        if (fp2_radar_retire_track(pool, i, room, &config->departure, history, decision, false, &events)) {
            emit_track_events(emit, context, &events);
        } else {
            ++i;
        }
    }
}

static void recover_track_origin(Fp2RadarTrackEstimate *estimate, const Fp2RadarTrackLifecycle *track,
                                 const Fp2RadarTrackPool *pool, bool stationary) {
    Fp2RadarTrackRecovery *r = &estimate->recovery;
    if (stationary && r->mode == 0) {
        if (++r->settled_passes < 3) {
            return;
        }
        memcpy(r->origin, track->state, sizeof(r->origin));
        r->mode = 1;
        r->displaced_passes = 0;
    }
    r->settled_passes = 0;
    if (r->mode == 0) {
        return;
    }

    const float dx = r->origin[0] - track->state[0];
    const float dy = r->origin[1] - track->state[1];
    const float distance = dy * dy + dx * dx;
    if (r->displaced_passes == 0) {
        if ((double)distance > 0.09) {
            memset(r->nearby_slots, 0, sizeof(r->nearby_slots));
            r->mode = 1;
            r->displaced_passes = 1;
            for (size_t i = 0; i < pool->active_count; ++i) {
                const Fp2RadarTrackLifecycle *other = &pool->active[i];
                const float peer_x = track->state[0] - other->state[0];
                const float peer_y = track->state[1] - other->state[1];
                if (track->slot != other->slot && peer_y * peer_y + peer_x * peer_x < 2.25f) {
                    r->nearby_slots[other->slot] = true;
                    r->mode = 2;
                }
            }
        }
        return;
    }
    if (++r->displaced_passes < 40 && r->mode >= 2 && !(distance > 2.25f)) {
        for (size_t i = 0; i < pool->active_count; ++i) {
            const Fp2RadarTrackLifecycle *other = &pool->active[i];
            if (other->slot == track->slot || !r->nearby_slots[other->slot] ||
                (!track->dynamic_support && !other->dynamic_support) ||
                (double)fabsf(track->state[0] - other->state[0]) > 0.3 ||
                (double)fabsf(track->state[1] - other->state[1]) > 0.3 ||
                (r->overlap_passes != 0 && r->overlap_slot != other->slot)) {
                continue;
            }
            r->overlap_slot = other->slot;
            if (++r->overlap_passes < 3) {
                return;
            }
            estimate->tag = FP2_RADAR_TRACK_TAG_SAVED_STATE;
            memcpy(estimate->saved_state, r->origin, sizeof(r->origin));
            memset(r, 0, sizeof(*r));
            return;
        }
        return;
    }
    memset(r, 0, sizeof(*r));
}

static void track_centroid_gates(Fp2RadarTrackEstimate *estimate, const Fp2RadarPrediction *prediction,
                                 const Fp2RadarTrackObservations *observations,
                                 float speed_threshold, bool *no_motion_measurement) {
    const unsigned support = observations->dynamic_count + observations->static_count;
    const float snr = observations->snr;
    const float *m = estimate->measurement;
    const double speed = sqrtf(m[3] * m[3] + m[2] * m[2]);
    const float range = sqrtf(m[1] * m[1] + m[0] * m[0]);
    const float bearing = track_bearing(m[0] + FLT_MIN, m[1]);
    const bool far = 180.0 * (fabs((double)bearing) / (double)0x1.921fb6p+1f) > 40.0 ||
                     range > 5.0f || fabsf(prediction->state[0]) > 2.0f;
    const bool reassigned = observations->replaced_count != 0;
    const double threshold = speed_threshold;
    bool reject;
    if (far) {
        const bool very_weak = speed < threshold - 0.05 && support < 4 && snr < 300.0f;
        if (very_weak && reassigned) {
            memcpy(estimate->measurement, prediction->state, sizeof(estimate->measurement));
            ++estimate->rejected_centroids;
        }
        const bool persistent = estimate->rejected_centroids > 4;
        reject = (very_weak && !reassigned) ||
                 (speed < threshold - (reassigned ? 0.15 : 0.10) && support < (reassigned ? 6u : 4u) &&
                  snr < 600.0f) ||
                 (persistent && ((speed < threshold + 0.2 && snr < 600.0f) ||
                                 (support < 6 && snr < 600.0f) || snr < 100.0f));
    } else {
        const bool persistent = estimate->rejected_centroids > 4;
        reject = (speed < threshold && support < 6 && snr < 400.0f) ||
                 (persistent && ((speed < threshold + (reassigned ? 0.30 : 0.25) && snr < 800.0f) ||
                                 (support < 6 && snr < 800.0f) || snr < 100.0f));
    }
    if (reject) {
        memcpy(estimate->measurement, prediction->state, sizeof(estimate->measurement));
        ++estimate->rejected_centroids;
    } else {
        estimate->rejected_centroids = 0;
        *no_motion_measurement = false;
    }
    if (observations->dynamic_count >= 2 && observations->static_count >= 2 && estimate->rejected_centroids != 0) {
        estimate->rejected_centroids = 0;
        *no_motion_measurement = false;
    }
}

static void update_track_tags(Fp2RadarTrackEstimate *estimate, const Fp2RadarTrackLifecycle *track,
                               const Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room) {
    if (estimate->stationary_passes > 6) {
        estimate->tag = 254;
    }
    if (estimate->stationary_passes != 0) {
        estimate->saved_tag_passes = 0;
    }
    if (estimate->tag != FP2_RADAR_TRACK_TAG_SAVED_STATE && track->dynamic_support && track->static_support &&
        !track_mask_bit(room->room_mask, room->placement, track->state, true)) {
        memcpy(estimate->saved_state, track->state, sizeof(track->state));
    }
    const bool nearby = track_near_another(pool->active, pool->active_count, track->slot, track->state, 2.0f,
                                          pool->lifecycle.startup_hold != 0);
    if (nearby && estimate->tag == 254) {
        estimate->tag = FP2_RADAR_TRACK_TAG_SAVED_STATE;
    }
    if (estimate->tag == FP2_RADAR_TRACK_TAG_SAVED_STATE && estimate->saved_tag_passes < 31) {
        ++estimate->saved_tag_passes;
    }
    if (estimate->stationary_passes == 0 &&
        (estimate->tag == 254 || nearby ||
         (estimate->tag == FP2_RADAR_TRACK_TAG_SAVED_STATE && estimate->saved_tag_passes >= 31))) {
        estimate->tag = UINT8_MAX;
        estimate->rejected_centroids = 0;
        estimate->saved_tag_passes = 0;
    }
}

static size_t track_feature_cloud(const Fp2RadarPointOrientation *orientation,
                                  const Fp2RadarPreparedPoint *points, const uint16_t *indices, size_t count,
                                  const float center[D], bool newborn, Fp2RadarPosturePoint *cloud,
                                  float *radial, uint8_t *moving_points) {
    uint16_t nearest[FP2_RADAR_POSTURE_POINTS];
    float distances[FP2_RADAR_POSTURE_POINTS];
    size_t selected = 0;
    unsigned moving = 0;
    for (size_t i = 0; i < count; ++i) {
        const uint16_t index = indices[i];
        const Fp2RadarPreparedPoint *point = &points[index];
        moving += fabs((double)point->polar.radial_velocity) > 0.0001;
        if (newborn && selected == FP2_RADAR_POSTURE_POINTS) {
            break;
        }
        float distance = 0.0f;
        if (!newborn) {
            const float dx = center[0] - point->cartesian.x;
            const float dy = center[1] - point->cartesian.y;
            distance = dx * dx + dy * dy;
        }
        size_t position = selected;
        if (position == FP2_RADAR_POSTURE_POINTS) {
            --position;
            if (!(distance < distances[position])) {
                continue;
            }
        } else {
            ++selected;
        }
        while (position > 0 && distance < distances[position - 1]) {
            nearest[position] = nearest[position - 1];
            distances[position] = distances[position - 1];
            --position;
        }
        nearest[position] = index;
        distances[position] = distance;
    }

    const float tilt = point_tilt(orientation);
    const bool reverse = reverse_point_angles(orientation);
    for (size_t i = 0; i < selected; ++i) {
        const Fp2RadarPoint *point = &points[nearest[i]].polar;
        const float elevation = reverse ? -point->elevation - tilt : point->elevation + tilt;
        const float sin_elevation = point_trig(elevation, false);
        const float cos_elevation = point_trig(elevation, true);
        const float projected_range = cos_elevation * point->range;
        const float projected_velocity = cos_elevation * point->radial_velocity;
        const float sin_azimuth = point_trig(point->azimuth, false);
        const float cos_azimuth = point_trig(point->azimuth, true);
        cloud[i] = (Fp2RadarPosturePoint){
            .x = sin_azimuth * projected_range,
            .y = cos_azimuth * projected_range,
            .height = sin_elevation * point->range,
            .velocity = {sin_azimuth * projected_velocity, cos_azimuth * projected_velocity,
                         sin_elevation * point->radial_velocity},
        };
        radial[i] = point->radial_velocity;
    }
    *moving_points = newborn ? 0 : (uint8_t)moving;
    return selected;
}

static void update_track_features(Fp2RadarTrackPool *pool, size_t index, const Fp2RadarFrameConfig *config,
                                  const Fp2RadarPreparedPoint *points, const uint16_t *indices, size_t count,
                                  const float center[D], bool newborn, bool nearby) {
    Fp2RadarTrackLifecycle *track = &pool->active[index];
    Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
    Fp2RadarPosturePoint cloud[FP2_RADAR_POSTURE_POINTS];
    float radial[FP2_RADAR_POSTURE_POINTS];
    uint8_t moving_points = 0;
    size_t selected = 0;
    if (config->classify_posture || config->classify_person) {
        selected = track_feature_cloud(&config->orientation, points, indices, count, center, newborn,
                                       cloud, radial, &moving_points);
    }
    if (pool->person_tracks) {
        Fp2RadarPersonSlot slots[FP2_RADAR_TRACK_SLOTS];
        Fp2RadarPersonFrame frames[FP2_RADAR_TRACK_SLOTS];
        person_slots(pool, config->classify_person, slots, frames);
        selected = fp2_radar_person_track_update(slots, pool->active_count, index, config->person_model,
                                                 cloud, radial, selected);
        track->state[0] = frames[index].center.x;
        track->state[1] = frames[index].center.y;
        if (!newborn) {
            fp2_radar_refresh_track_reference(pool, index, &config->room, config->association.timeout_region_margin,
                                              nearby);
        }
    }
    if (config->classify_posture && config->posture) {
        estimate->pose = fp2_radar_posture_step(&config->posture[track->slot], cloud, selected,
                                                count != 0, moving_points);
    }
}

static bool near_confirmed_track(const Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycle *track) {
    if (pool->lifecycle.startup_hold) {
        return false;
    }
    for (size_t i = 0; i < pool->active_count; ++i) {
        const Fp2RadarTrackLifecycle *other = &pool->active[i];
        const float dx = track->state[0] - other->state[0];
        const float dy = track->state[1] - other->state[1];
        if (other != track && other->confirmed && track_active(other) &&
            (other->status == 252 || other->counted) && dy * dy + dx * dx < 4.0f) {
            return true;
        }
    }
    return false;
}





static bool update_tracks(Fp2RadarTrackPool *pool, const Fp2RadarMotionModel *model,
                          const Fp2RadarPreparedPoint *points, const Fp2RadarPointPass *pass,
                          const Fp2RadarFrameAssociation *association, const Fp2RadarTrackLifecycleConfig *room,
                          const Fp2RadarFrameUpdateConfig *config, Fp2RadarFrameUpdate *result,
                          const Fp2RadarFrameConfig *frame_config) {
    const size_t moving = pass->dynamic_count;
    const size_t stationary = pass->static_count;
    if (moving > FP2_RADAR_FRAME_POINTS || stationary > FP2_RADAR_FRAME_POINTS - moving) {
        return false;
    }
    *result = (Fp2RadarFrameUpdate){
        .startup_cleared_slot = UINT8_MAX, .no_motion_measurement = true, .no_point_support = true,
    };
    for (size_t i = 0; i < pool->active_count; ++i) {
        Fp2RadarTrackLifecycle *track = &pool->active[i];
        const uint8_t slot = track->slot;
        Fp2RadarTrackEstimate *estimate = &pool->estimates[slot];
        const Fp2RadarPrediction *prediction = &association->track[slot];
        const bool stationary_track = stored_track_stationary(estimate, 0.5f);
        Fp2RadarTrackObservations observations;
        fp2_radar_collect_observations(estimate->id, points, association->points, moving, stationary, &observations);
        track->dynamic_support = observations.dynamic_count;
        track->static_support = observations.static_count;
        const unsigned support = observations.dynamic_count + observations.static_count;
        estimate->point_support = (uint8_t)support;
        estimate->support_snr = observations.snr;
        const float posture_center[D] = {track->state[0], track->state[1]};

        if (track->age == 1 && pool->lifecycle.startup_hold == 1 && support && track_active(track) && track->counted &&
            !track_mask_bit(room->room_mask, room->placement, track->state, true)) {
            pool->lifecycle.startup_hold = 0;
            result->startup_cleared_slot = slot;
            track->confirmed = true;
            memcpy(track->last_room_state, track->state, sizeof(track->state));
        }
        ++track->age;
        fp2_radar_push_track_history(estimate->history.passes, support != 0);
        if (support == 0) {
            memcpy(estimate->measurement, prediction->state, sizeof(estimate->measurement));
            ++track->missed_passes;
            ++estimate->rejected_centroids;
            ++estimate->stationary_passes;
        } else {
            result->no_point_support = false;
            if (!config->bypass_centroid_gates && observations.dynamic_count && observations.static_count) {
                ++track->movement_passes;
            }
            const bool weighted = fp2_radar_form_centroid(prediction, &observations, config->prediction_weight,
                                                         estimate->measurement);
            if (!weighted) {
                ++track->missed_passes;
                estimate->rejected_centroids = config->bypass_centroid_gates ? 1 : estimate->rejected_centroids + 1;
            } else if (config->bypass_centroid_gates
            ) {
                estimate->snr = observations.snr;
                estimate->rejected_centroids = 0;
                ++track->movement_passes;
                track->missed_passes = 0;
            } else {
                track_centroid_gates(estimate, prediction, &observations, config->speed_threshold,
                                     &result->no_motion_measurement);
                estimate->snr = observations.snr;
                const bool reference = track_mask_bit(room->timeout_mask, room->placement, track->state, false);
                const bool nearby = track_near_another(pool->active, pool->active_count, slot, track->state,
                                                       1.2f, pool->lifecycle.startup_hold != 0);
                if ((nearby && !reference && !track_mask_bit(room->room_mask, room->placement, track->state, true)) ||
                    (support >= 2 && !(reference && config->motion_guard))) {
                    track->missed_passes = 0;
                }
                if ((observations.dynamic_count < 4 || observations.static_count == 0) && stationary_track) {
                    ++estimate->stationary_passes;
                } else {
                    estimate->stationary_passes = 0;
                }
            }
        }

        Fp2RadarCorrection correction = estimate->filter;
        memcpy(correction.state, track->state, sizeof(correction.state));
        if (fp2_radar_correct(model, prediction, &association->inverse[slot], estimate->measurement,
                              observations.dynamic_count,
                              track->missed_passes, &correction)) {
            estimate->alternate_room_position = false;
            memcpy(track->state, correction.state, sizeof(track->state));
        } else {
            memcpy(estimate->measurement, track->state, sizeof(estimate->measurement));
        }
        estimate->filter.covariance = correction.covariance;
        estimate->filter.gain = correction.gain;
        const float *s = track->state;
        estimate->speed = sqrtf(s[3] * s[3] + s[2] * s[2]);
        estimate->range = sqrtf(s[1] * s[1] + s[0] * s[0]);
        estimate->bearing = track_bearing(s[0] + FLT_MIN, s[1]);
        estimate->missed_dynamic_history = (estimate->missed_dynamic_history << 1) | (observations.dynamic_count == 0);
        if (support == 0) {
            {
                track->state[2] = 0.0f;
                track->state[3] = 0.0f;
            }
        }
        update_track_tags(estimate, track, pool, room);
        recover_track_origin(estimate, track, pool, stationary_track);
        if (estimate->position_count < 10) {
            ++estimate->position_count;
        } else {
            memmove(&estimate->positions[0], &estimate->positions[1], 9 * sizeof(estimate->positions[0]));
        }
        memcpy(estimate->positions[estimate->position_count - 1], track->state, sizeof(track->state));
        if (frame_config && (pool->person_tracks || frame_config->classify_posture)) {
            const float *center = frame_config->classify_person ? prediction->state : posture_center;
            const bool nearby = pool->person_tracks && near_confirmed_track(pool, track);
            update_track_features(pool, i, frame_config, points, observations.indices, support, center, false, nearby);
        }
    }
    return true;
}

bool fp2_radar_update_tracks(Fp2RadarTrackPool *pool, const Fp2RadarMotionModel *model,
                              const Fp2RadarPreparedPoint *points, const Fp2RadarPointPass *pass,
                              const Fp2RadarFrameAssociation *association, const Fp2RadarTrackLifecycleConfig *room,
                              const Fp2RadarFrameUpdateConfig *config, Fp2RadarFrameUpdate *result) {
    return update_tracks(pool, model, points, pass, association, room, config, result, NULL);
}
