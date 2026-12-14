#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

void fp2_radar_default_frame_config(Fp2RadarFrameConfig *config, float frame_seconds) {
    *config = (Fp2RadarFrameConfig){
        .room = {
            .single_track_timeout = 80, .general_timeout = 50, .occluded_timeout = 80,
            .timeout_region_timeout = 20, .minimum_missed_permille = 950, .confirmation_age = 15,
            .masked_outside_zone_timeout = 12000,
        },
        .association = {
            .radius = 1.0f, .fallback_radius = 1.0f, .reserve_radius = 1.2f, .timeout_region_margin = 1.0f,
        },
        .update = {.prediction_weight = 0.0001f, .speed_threshold = 0.3f},
        .birth = {
            .cluster_radius = 1.0f, .timeout_region_margin = 1.0f, .minimum_dynamic = 2,
            .minimum_static = 4, .occupied_room_dynamic = 2, .occupied_room_static = 6,
        },
        .finish = {
            .retention = {
                .base_missed_permille = 900, .long_missed_permille = 990, .longest_missed_permille = 995,
                .maximum_windows = {200, 400, 2000}, .stationary_timeout = 24000,
            },
            .departure.timeout_region_margin = 1.0f,
            .initial_window = 80,
        },
        .birth_windows = {80, 200, 400, 2000},
        .height_limit = 10.0f,
        .room_margin = 0.5f,
    };
    fp2_radar_motion_model(frame_seconds, &config->motion, &config->initial_covariance);
}

void fp2_radar_init_frame_tracker(Fp2RadarFrameTracker *tracker) {
    tracker->background = (Fp2RadarPointHistory){0};
    fp2_radar_init_track_pool(&tracker->tracks);
    tracker->previous_elevation = 0.0f;
}

static void emit_startup_motion(Fp2RadarTrackPool *pool, uint8_t slot,
                                const Fp2RadarTrackDepartureConfig *config,
                                Fp2RadarEmitTrackEvent emit, void *context) {
    if (slot == UINT8_MAX) {
        return;
    }
    for (size_t i = 0; i < pool->active_count; ++i) {
        if (pool->active[i].slot == slot) {
            Fp2RadarTrackDeparture events = {0};
            track_motion(pool, slot, pool->active[i].last_room_state, config, false, 1, &events);
            emit_track_events(emit, context, &events);
            return;
        }
    }
}




bool fp2_radar_process_frame(Fp2RadarFrameTracker *tracker, const Fp2RadarFrameConfig *config,
                              const Fp2RadarFrameDescriptor *frame, const Fp2RadarPoint *points,
                              const Fp2RadarBackgroundCell *saved_background, Fp2RadarFrameWorkspace *workspace,
                              Fp2RadarEmitTrackEvent emit, void *context) {
    const Fp2RadarTrackLifecycleConfig *room = &config->room;
    if (room->zone_count > FP2_RADAR_MAX_ZONES || (room->zone_count && !room->zones)) {
        return false;
    }
    const Fp2RadarPointConfig point_config = {
        .orientation = config->orientation, .height_limit = config->height_limit, .room_margin = config->room_margin,
        .placement = room->placement, .room_mask = room->room_mask, .zones = room->zones, .zone_count = room->zone_count,
    };
    if ((!points && (frame->dynamic_count || frame->static_count)) ||
        !fp2_radar_prepare_points(&tracker->background, &point_config, frame, points, workspace->points,
                                   FP2_RADAR_FRAME_POINTS, saved_background, &workspace->point_pass)) {
        return false;
    }

    Fp2RadarTrackPool *pool = &tracker->tracks;
    pool->person_tracks = config->person_model ? config->person_tracks : NULL;
    pool->classify_person = config->classify_person;
    Fp2RadarTrackFinishConfig finish = config->finish;
    finish.motion_guard = config->update.motion_guard;
    finish.initial_window = config->birth_windows[0];
    finish.departure.timeout_region_margin = config->association.timeout_region_margin;
    const Fp2RadarPointPass *pass = &workspace->point_pass;
    if (pass->background_completed && emit) {
        emit(context, FP2_RADAR_TRACK_EVENT_BACKGROUND_READY, 1);
    }
    if (pass->background_completed || track_mask_configured(room->fallback_mask)) {
        for (size_t i = 0; i < pool->active_count; ++i) {
            const Fp2RadarTrackLifecycle *track = &pool->active[i];
            const float origin[D] = {track->origin_x, track->origin_y};
            if (track_counted(track) && track_mask_bit(room->fallback_mask, room->placement, origin, true)) {
                Fp2RadarTrackDeparture events;
                fp2_radar_retire_track(pool, i, room, &finish.departure, &tracker->background,
                                        FP2_RADAR_KEEP_TRACK, true, &events);
                emit_track_events(emit, context, &events);
                break;
            }
        }
    }

    if (!fp2_radar_associate_tracks(pool, &config->motion, workspace->points, pass, room,
                                    &config->association, &workspace->association)) {
        return false;
    }
    emit_startup_motion(pool, workspace->association.startup_cleared_slot, &finish.departure, emit, context);
    if (!update_tracks(pool, &config->motion, workspace->points, pass, &workspace->association,
                       room, &config->update, &workspace->update, config)) {
        return false;
    }
    emit_startup_motion(pool, workspace->update.startup_cleared_slot, &finish.departure, emit, context);
    fp2_radar_retire_false_tracks(pool, room, &finish.departure, &tracker->background, emit, context);

    Fp2RadarTrackBirthConfig birth = config->birth;
    birth.motion_guard = config->update.motion_guard;
    birth.bypass_motion_guard = config->update.bypass_centroid_gates;
    birth.timeout_region_margin = config->association.timeout_region_margin;
    uint8_t born_slot;
    if (fp2_radar_birth_track(pool, workspace->points, workspace->association.points, pass, room, &birth,
                             &config->initial_covariance, config->birth_windows, &workspace->seed, &born_slot)) {
        Fp2RadarTrackEstimate *estimate = &pool->estimates[born_slot];
        if (config->posture) {
            fp2_radar_posture_reset(&config->posture[born_slot], estimate->pose);
        }
        if (pool->person_tracks) {
            fp2_radar_person_track_reset(&pool->person_tracks[born_slot], config->classify_person,
                                          estimate->retained_track >= 0);
        }
        if (pool->person_tracks || config->classify_posture) {
            const Fp2RadarTrackSeed *seed = &workspace->seed;
            const size_t count = (size_t)seed->dynamic_count + seed->static_count;
            update_track_features(pool, pool->active_count - 1, config, workspace->points,
                                  seed->point_indices, count, seed->state, true, false);
        }
    }
    fp2_radar_finish_tracks(pool, workspace->points, pass, &tracker->background, room, &finish, emit, context);
    project_tracks(pool, room, config->update.bypass_centroid_gates, &workspace->report,
                   &tracker->background, &finish.departure, emit, context);
    workspace->elevation_degrees = fp2_radar_frame_elevation(workspace->points, workspace->association.points,
                                                           (size_t)pass->dynamic_count + pass->static_count,
                                                           workspace->report.count, &tracker->previous_elevation);
    return true;
}
