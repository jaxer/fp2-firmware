#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

static void emit_zone_event(Fp2RadarEmitZoneEvent emit, void *context, uint8_t zone,
                            uint16_t attribute, uint8_t value) {
    if (emit) {
        emit(context, attribute, (uint16_t)((uint16_t)zone << 8) | value);
    }
}

static void update_zone(Fp2RadarZone *zone, const Fp2RadarTrack *const *eligible, size_t count,
                        uint32_t mount, uint8_t hold_passes,
                        Fp2RadarEmitZoneEvent emit, void *context) {
    bool has_target = false;
    bool close = false;
    bool away = false;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarTrack *track = eligible[i];
        uint8_t *previous = &zone->track_class[track->id];
        has_target |=
            fp2_radar_zone_contains(zone->raw, mount, track->x, track->y);
        switch (fp2_radar_zone_class(zone->expanded, mount, track->x, track->y)) {
        case 3:
            close |= *previous != 3 && *previous != 5;
            *previous = 5;
            break;
        case 1:
            if (*previous == 3 || *previous == 5) {
                away = true;
                *previous = 2;
            }
            break;
        case 0:
            away |= *previous != 0 && *previous != 2;
            *previous = 0;
            break;
        }
    }
    if (!zone->suppress_close_away) {
        if (away) {
            emit_zone_event(emit, context, zone->id, ZONE_EVENT, ZONE_AWAY);
        }
        if (close) {
            emit_zone_event(emit, context, zone->id, ZONE_EVENT, ZONE_CLOSE);
        }
    }
    if (zone->occupancy_hold != 0) {
        if (zone->occupancy_hold < hold_passes) {
            ++zone->occupancy_hold;
        } else if (!has_target) {
            zone->occupancy_hold = 0;
        }
    }
    if (zone->occupied != has_target && (has_target || zone->occupancy_hold == 0)) {
        zone->occupied = has_target;
        zone->occupancy_hold = has_target ? 1 : 0;
        emit_zone_event(emit, context, zone->id, ZONE_EVENT, has_target ? ZONE_ENTERED : ZONE_LEFT);
        emit_zone_event(emit, context, zone->id, ZONE_OCCUPANCY, has_target);
        emit_zone_event(emit, context, zone->id, ZONE_EVENT, has_target ? ZONE_ACTIVE : ZONE_CLEAR);
    }
}



static void project_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                           bool bypass_position_hold, Fp2RadarTrackReport *report, Fp2RadarPointHistory *history,
                           const Fp2RadarTrackDepartureConfig *departure, Fp2RadarEmitTrackEvent emit, void *context) {
    memset(report, 0, sizeof(*report));
    const size_t count = pool->active_count;
    for (size_t i = 0; i < count; ++i) {
        Fp2RadarTrackLifecycle *track = &pool->active[i];
        Fp2RadarTrackEstimate *estimate = &pool->estimates[track->slot];
        const bool allowed = !track_mask_bit(room->room_mask, room->placement, track->state, true);
        if (pool->lifecycle.startup_hold || !track_counted(track)) {
            if (allowed) {
                memcpy(estimate->report_cache, track->state, sizeof(estimate->report_cache));
            }
            continue;
        }

        const float *state = track->state;
        bool position_held = false;
        if (allowed) {
            const float *last_room = track->state;
            if ((estimate->tag == FP2_RADAR_TRACK_TAG_SAVED_STATE || estimate->alternate_room_position) &&
                !track_mask_bit(room->room_mask, room->placement, estimate->saved_state, true)) {
                last_room = estimate->saved_state;
            }
            memcpy(track->last_room_state, last_room, sizeof(track->last_room_state));
            const float dx = state[0] - estimate->report_cache[0];
            const float dy = state[1] - estimate->report_cache[1];
            position_held = !bypass_position_hold && (double)(dy * dy + dx * dx) <= 0.09
                ;
        } else {
            state = track->last_room_state;
            if (track_mask_bit(room->room_mask, room->placement, state, true)) {
                report->outside_room_slots |= (uint16_t)(1u << track->slot);
                if (history) {
                    Fp2RadarTrackDeparture events;
                    fp2_radar_retire_track(pool, i, room, departure, history, FP2_RADAR_KEEP_TRACK, true, &events);
                    emit_track_events(emit, context, &events);
                    // A recycled node is at the free-list tail. With a reset,
                    // the later nodes are appended after it with startup held.
                    if (!events.empty_report) {
                        break;
                    }
                }
                continue;
            }
        }

        const float x = position_held ? estimate->report_cache[0] : state[0];
        const float y = position_held ? estimate->report_cache[1] : state[1];
        const uint8_t zone = first_zone(room->zones, room->zone_count, room->placement, x, y);
        track->zone = zone;
        uint8_t target_status = FP2_RADAR_PERSON_OTHER;
        if (pool->person_tracks) {
            Fp2RadarPersonTrack *person = &pool->person_tracks[track->slot];
            person->reported_subtype = pool->classify_person ? person->subtype : FP2_RADAR_PERSON_OTHER;
            if (person->reported_subtype == FP2_RADAR_PERSON_STATIONARY) {
                Fp2RadarStationaryReference *reference = &pool->stationary_references[track->slot];
                if (reference->center.y == 0.0f) {
                    reference->center = (Fp2RadarPersonCenter){track->state[0], track->state[1]};
                }
                person->reported_subtype = FP2_RADAR_PERSON_MOVING;
            }
            target_status = (uint8_t)person->reported_subtype;
        }
        release_retained_track(pool, estimate);
        if (zone > 0 && zone <= FP2_RADAR_MAX_ZONES) {
            ++report->zone_counts[zone];
        }
        const size_t index = report->count++;
        report->tracks[index] = (Fp2RadarTrack){
            .x = x, .y = y, .vx = state[2], .vy = state[3], .snr_statistic = estimate->snr,
            .id = track->slot, .pose = estimate->pose, .zone = zone, .status = target_status,
        };
        report->ages[index] = track->age;
        report->rotating_ids[index] = estimate->id;
        report->position_status[index] = !position_held;
        if (stored_track_stationary(estimate, 0.3f)) {
            memcpy(estimate->report_cache, (const float[D]){x, y, state[2], state[3]},
                   sizeof(estimate->report_cache));
        }
    }
    memcpy(pool->reported_zone_counts, report->zone_counts, sizeof(pool->reported_zone_counts));
}

void fp2_radar_project_tracks(Fp2RadarTrackPool *pool, const Fp2RadarTrackLifecycleConfig *room,
                              bool bypass_position_hold, Fp2RadarTrackReport *report) {
    project_tracks(pool, room, bypass_position_hold, report, NULL, NULL, NULL, NULL);
}

float fp2_radar_frame_elevation(const Fp2RadarPreparedPoint *points,
                                 const Fp2RadarPointAssociation *assignments,
                                 size_t point_count, size_t reported_count, float *previous) {
    float sum = 0.0f;
    size_t owned = 0;
    for (size_t i = 0; i < point_count; ++i) {
        if (assignments[i].owner < FP2_RADAR_POINT_RESERVED) {
            sum = points[i].polar.elevation + sum;
            ++owned;
        }
    }
    if (owned == 0) {
        return reported_count ? *previous : 0.0f;
    }
    *previous = 0x1.ca5dcp+5f * (sum / (float)owned);
    return *previous;
}
