#ifndef FP2_RADAR_IMPLEMENTATION
#error "Private tracker implementation: compile radar.c instead"
#endif

bool fp2_radar_valid_tracks(const Fp2RadarTrack *tracks, size_t count) {
    if (count > FP2_RADAR_TRACK_SLOTS) {
        return false;
    }
    uint16_t seen = 0;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t id = tracks[i].id;
        if (id >= FP2_RADAR_TRACK_SLOTS || (seen & (1u << id)) != 0) {
            return false;
        }
        seen |= (uint16_t)(1u << id);
    }
    return true;
}


static bool update_zones(Fp2RadarZoneHistory *history, Fp2RadarZone *zones, size_t zone_count,
                          const Fp2RadarTrack *tracks, size_t track_count, uint32_t mount,
                          uint8_t hold_passes,
                          Fp2RadarEmitZoneEvent emit, void *context) {
    if (zone_count > FP2_RADAR_MAX_ZONES || !fp2_radar_valid_tracks(tracks, track_count)) {
        return false;
    }
    bool zone_seen[FP2_RADAR_MAX_ZONES + 1] = {false};
    for (size_t i = 0; i < zone_count; ++i) {
        const uint8_t id = zones[i].id;
        if (id == 0 || id > FP2_RADAR_MAX_ZONES || zone_seen[id]) {
            return false;
        }
        zone_seen[id] = true;
    }
    bool present[FP2_RADAR_TRACK_SLOTS] = {false};
    const Fp2RadarTrack *eligible[FP2_RADAR_TRACK_SLOTS];
    size_t count = 0;
    for (size_t i = 0; i < track_count; ++i) {
        const Fp2RadarTrack *track = &tracks[i];
        if (track->status == 0 || (track->status == UINT8_MAX && history->eligible[track->id])) {
            eligible[count++] = track;
            present[track->id] = true;
        }
    }
    history->outside_zones = false;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarTrack *track = eligible[i];
        size_t z = 0;
        while (z < zone_count &&
               !fp2_radar_zone_contains(zones[z].raw, mount, track->x, track->y)) {
            ++z;
        }
        history->outside_zones |= z == zone_count;
    }
    for (size_t z = 0; z < zone_count; ++z) {
        Fp2RadarZone *zone = &zones[z];
        for (size_t id = 0; id < FP2_RADAR_TRACK_SLOTS; ++id) {
            if (history->present[id] && !present[id]) {
                zone->track_class[id] = 0;
            }
        }
        update_zone(zone, eligible, count, mount, hold_passes,
                    emit, context);
    }
    memcpy(history->eligible, present, sizeof(present));
    memcpy(history->present, present, sizeof(present));
    return true;
}

bool fp2_radar_update_zones(Fp2RadarZoneHistory *history, Fp2RadarZone *zones, size_t zone_count,
                            const Fp2RadarTrack *tracks, size_t track_count, uint32_t mount,
                            Fp2RadarEmitZoneEvent emit, void *context) {
    return update_zones(history, zones, zone_count, tracks, track_count, mount,
                        ZONE_HOLD_PASSES,
                        emit, context);
}

size_t fp2_radar_copy_eligible(const Fp2RadarZoneHistory *history,
                               const Fp2RadarTrack *tracks, size_t count, Fp2RadarTrack *output) {
    size_t written = 0;
    for (size_t i = 0; i < count; ++i) {
        if (history->eligible[tracks[i].id]) {
            output[written] = tracks[i];
            if (output[written].status == UINT8_MAX) output[written].status = 0;
            ++written;
        }
    }
    return written;
}

void fp2_radar_resolve_fall_zone(const Fp2RadarZone *zones, size_t zone_count, uint32_t mount,
                                 Fp2RadarTrack *target, uint8_t *previous_zone, bool edge_adjustment) {
    if (*previous_zone > 0 && *previous_zone <= FP2_RADAR_MAX_ZONES && *previous_zone != target->zone) {
        const float distance = edge_adjustment ? 0.3f : 0.0f;
        const float candidates[][2] = {
            {target->x + distance, target->y},
            {target->x - distance, target->y},
            {target->x, target->y + distance},
            {target->x, target->y - distance},
        };
        for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
            if (first_zone(zones, zone_count, mount, candidates[i][0], candidates[i][1]) == *previous_zone) {
                target->x = candidates[i][0];
                target->y = candidates[i][1];
                target->zone = *previous_zone;
                break;
            }
        }
    }
    *previous_zone = target->zone;
    target->zone = first_zone(zones, zone_count, mount, target->x, target->y);
}

void fp2_radar_update_fall_zones(Fp2RadarZoneHistory *history, Fp2RadarZone *zones, size_t zone_count,
                                 const Fp2RadarTrack *target, uint32_t mount,
                                 Fp2RadarEmitZoneEvent emit, void *context) {
    update_zones(history, zones, zone_count, target, target != NULL, mount,
                 FALL_ZONE_HOLD_PASSES,
                 emit, context);
}
