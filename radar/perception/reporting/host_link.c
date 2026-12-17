#include "host_link.h"
#include "normal_attributes.h"

#include <math.h>
#include <string.h>

enum {
    QUERY = FP2_WIRE_QUERY,
    WRITE = FP2_WIRE_WRITE,
    ACK = FP2_WIRE_ACK,
    RESPONSE = FP2_WIRE_RESPONSE,
    REPORT = FP2_WIRE_REPORT,
    SOFTWARE_VERSION = FP2_ATTR_SOFTWARE_VERSION,
    MOTION_EVENT = FP2_ATTR_MOTION_EVENT,
    ROOM_PRESENCE = FP2_ATTR_ROOM_PRESENCE,
    MONITORING_MODE = FP2_ATTR_MONITORING_MODE,
    PRIVACY_EXPANSION = FP2_ATTR_PRIVACY_EXPANSION,
    ROOM_MASK = FP2_ATTR_ROOM_MASK,
    TIMEOUT_MASK = FP2_ATTR_TIMEOUT_MASK,
    INTERFERENCE_MASK = FP2_ATTR_INTERFERENCE_MASK,
    DETECTION_SENSITIVITY = FP2_ATTR_DETECTION_SENSITIVITY,
    TARGETS_ENABLED = FP2_ATTR_TARGETS_ENABLED,
    BACKGROUND_LEARNING = FP2_ATTR_BACKGROUND_LEARNING,
    ZONE_MASK = FP2_ATTR_ZONE_MASK,
    WORKING_MODE = FP2_ATTR_WORKING_MODE,
    TARGET_SNAPSHOT = FP2_ATTR_TARGET_SNAPSHOT,
    INSTALLATION_ANGLE = FP2_ATTR_INSTALLATION_ANGLE,
    FALL_EVENT = FP2_ATTR_FALL_EVENT,
    INSTALLATION_ORIENTATION = FP2_ATTR_INSTALLATION_ORIENTATION,
    FALL_SENSITIVITY = FP2_ATTR_FALL_SENSITIVITY,
    BACKGROUND_SURVEY = FP2_ATTR_BACKGROUND_SURVEY,
    FIRMWARE_UPDATE = FP2_ATTR_FIRMWARE_UPDATE,
    TEMPERATURE = FP2_ATTR_TEMPERATURE,
    INTERFERENCE_SURVEY = FP2_ATTR_INTERFERENCE_SURVEY,
    SENSOR_ORIENTATION = FP2_ATTR_SENSOR_ORIENTATION,
    EDGE_CANDIDATE = FP2_ATTR_EDGE_CANDIDATE,
    AUTOMATIC_EDGE = FP2_ATTR_AUTOMATIC_EDGE,
    ZONE_SENSITIVITY = FP2_ATTR_ZONE_SENSITIVITY,
    ZONE_TYPE = FP2_ATTR_ZONE_TYPE,
    ZONE_CLOSE_AWAY_ENABLED = FP2_ATTR_ZONE_CLOSE_AWAY_ENABLED,
    TARGET_POSTURE = FP2_ATTR_TARGET_POSTURE,
    VISIT_STATISTICS = FP2_ATTR_VISIT_STATISTICS,
    SLEEP_STATUS = FP2_ATTR_SLEEP_STATUS,
    POSTURE_REPORTING = FP2_ATTR_POSTURE_REPORTING,
    VISIT_COUNT_ENABLED = FP2_ATTR_VISIT_COUNT_ENABLED,
    MEMBER_TRACKING = FP2_ATTR_MEMBER_TRACKING,
    AI_PERSON_DETECTION = FP2_ATTR_AI_PERSON_DETECTION,
    REALTIME_PEOPLE = FP2_ATTR_REALTIME_PEOPLE,
    PEAK_PEOPLE = FP2_ATTR_PEAK_PEOPLE,
    VISITS_SINCE_REPORT = FP2_ATTR_VISITS_SINCE_REPORT,
    SLEEP_ZONE_MOUNT = FP2_ATTR_SLEEP_ZONE_MOUNT,
    SLEEP_ZONE_SIZE = FP2_ATTR_SLEEP_ZONE_SIZE,
    ROOM_PLACEMENT = FP2_ATTR_ROOM_PLACEMENT,
    DWELL_TIME_ENABLED = FP2_ATTR_DWELL_TIME_ENABLED,
    WALKING_DISTANCE_ENABLED = FP2_ATTR_WALKING_DISTANCE_ENABLED,
    WALKING_DISTANCE_TOTAL = FP2_ATTR_WALKING_DISTANCE_TOTAL,
    ZONE_PEAK_PEOPLE = FP2_ATTR_ZONE_PEAK_PEOPLE,
    BED_HEIGHT = FP2_ATTR_BED_HEIGHT,
    INSTALLATION_HEIGHT = FP2_ATTR_INSTALLATION_HEIGHT,
    FALL_DELAY = FP2_ATTR_FALL_DELAY,
    FALL_BLIND_MASK = FP2_ATTR_FALL_BLIND_MASK,
    ZONE_ACTIVATION_LIST = FP2_ATTR_ZONE_ACTIVATION_LIST,
    BYTE = FP2_VALUE_BYTE,
    WORD = FP2_VALUE_WORD,
    DWORD = FP2_VALUE_DWORD,
    BOOLEAN = FP2_VALUE_BOOLEAN,
    LENGTH_PREFIXED = FP2_VALUE_LENGTH_PREFIXED,
    OCTETS = FP2_VALUE_OCTETS,
    SLEEP_BED_SAVE_PASS = 185,
    SLEEP_BED_LAST_PASS = 200,
    MASK_WRITE_SIZE = 5 + FP2_RADAR_MASK_BYTES,
    ZONE_WRITE_SIZE = 6 + FP2_RADAR_MASK_BYTES,
    ZONE_ACTIVATION_BYTES = 32,
    TARGET_PAYLOAD_SIZE = 6 + FP2_RADAR_TRACK_SLOTS * FP2_RADAR_TARGET_BYTES,
    NORMAL_WALK_REPORT_PASSES = 12000,
    FALL_WALK_REPORT_PASSES = 15000,
    REALTIME_PEOPLE_PASSES = 8,
    PEAK_PEOPLE_PASSES = 400,
    VISIT_TOTAL_REPORT_PASSES = 72,
    VISIT_STATISTICS_PASSES = 12000,
};

static void send_payload(Fp2RadarHostLink *link, uint8_t operation, const uint8_t *payload,
                         size_t size) {
    Fp2RadarHostReportBuffer *reports = link->deferred_reports;
    if (operation == REPORT && reports) {
        if (size + 2 <= sizeof(reports->bytes) - reports->size) {
            uint8_t *record = reports->bytes + reports->size;
            record[0] = (uint8_t)(size >> 8);
            record[1] = (uint8_t)size;
            memcpy(record + 2, payload, size);
            reports->size += 2 + size;
            return;
        }
        fp2_radar_host_flush_reports(link, reports);
    }
    uint8_t frame[FP2_WIRE_FRAME_OVERHEAD + TARGET_PAYLOAD_SIZE];
    const uint8_t sequence = operation == RESPONSE ? 4 : link->next_sequence++;
    const size_t written =
        fp2_wire_encode(frame, sizeof(frame), sequence, operation, payload, size);
    if (written != 0 && link->write != NULL) {
        link->write(link->write_context, frame, written);
    }
}

void fp2_radar_host_flush_reports(Fp2RadarHostLink *link, Fp2RadarHostReportBuffer *reports) {
    link->deferred_reports = NULL;
    for (size_t offset = 0; offset < reports->size;) {
        const uint8_t *record = reports->bytes + offset;
        const size_t size = ((size_t)record[0] << 8) | record[1];
        send_payload(link, REPORT, record + 2, size);
        offset += 2 + size;
    }
    reports->size = 0;
}

static void send_scalar(Fp2RadarHostLink *link, uint8_t operation, uint16_t attribute, uint8_t tag,
                        uint32_t value) {
    uint8_t payload[7] = {(uint8_t)(attribute >> 8), (uint8_t)attribute, tag};
    const unsigned size = tag == DWORD ? 4 : tag == WORD ? 2 : 1;
    for (unsigned byte = 0; byte < size; ++byte) {
        payload[3 + byte] = (uint8_t)(value >> (8 * (size - byte - 1)));
    }
    send_payload(link, operation, payload, 3 + size);
}

static void send_zone_report(void *context, uint16_t attribute, uint16_t value) {
    send_scalar(context, REPORT, attribute, WORD, value);
}

#ifdef FP2_RADAR_CAPTURE
void fp2_radar_host_capture_report(Fp2RadarHostLink *link, uint16_t id, uint32_t value) {
    send_scalar(link, REPORT, id, DWORD, value);
}
#endif

static void send_scene_mode(Fp2RadarHostLink *link, uint8_t operation) {
    if (link->sleep_enabled) {
        link->scene_mode = FP2_RADAR_SCENE_SLEEP;
    }
    send_scalar(link, operation, WORKING_MODE, BYTE, link->scene_mode);
}

static size_t zone_index(const Fp2RadarHostLink *link, uint8_t id) {
    size_t i = 0;
    while (i < link->zone_count && link->zones[i].id != id) {
        ++i;
    }
    return i;
}

static void reset_zone_properties(Fp2RadarHostLink *link, uint8_t id) {
    link->zone_retention[id] = (Fp2RadarTrackZoneRetention){.type = 3};
    link->zone_close_away_suppressed[id] = 0;
}

static bool set_zone(Fp2RadarHostLink *link, uint8_t id, const uint8_t *mask) {
    const uint8_t empty[FP2_RADAR_MASK_BYTES] = {0};
    if (id > FP2_RADAR_MAX_ZONES) {
        return false;
    }
    if (id == 0) {
        for (size_t i = 0; i < link->zone_count; ++i) {
            reset_zone_properties(link, link->zones[i].id);
        }
        memset(link->zones, 0, sizeof(link->zones));
        memset(link->room_mask, 0, sizeof(link->room_mask));
        memset(link->timeout_mask, 0, sizeof(link->timeout_mask));
        memset(link->fallback_mask, 0, sizeof(link->fallback_mask));
        memset(link->scene_settings.fall_mask, 0, sizeof(link->scene_settings.fall_mask));
        link->zone_count = 0;
        link->settings_changes |= (1u << FP2_RADAR_SETTINGS_BOOT_SELECTOR) - 1;
        return true;
    }

    const size_t index = zone_index(link, id);
    const bool was_active = index < link->zone_count;
    const bool is_empty = memcmp(empty, mask, sizeof(empty)) == 0;
    if (was_active && memcmp(link->zones[index].raw, mask, sizeof(empty)) == 0) {
        return true;
    }
    if (!was_active && is_empty) {
        return true;
    }

    // Changed existing zones are removed and reinserted at the tail. A nonempty
    // edit preserves the zone's live state. Creation and deletion reset it.
    Fp2RadarZone zone = {0};
    if (was_active) {
        zone = link->zones[index];
        --link->zone_count;
        memmove(link->zones + index, link->zones + index + 1,
                (link->zone_count - index) * sizeof(zone));
    }
    if (!is_empty) {
        zone.id = id;
        memcpy(zone.raw, mask, sizeof(zone.raw));
        fp2_radar_expand_zone(zone.raw, zone.expanded, link->expansion);
        link->zones[link->zone_count++] = zone;
    }
    if (!was_active || is_empty) {
        reset_zone_properties(link, id);
    }
    link->settings_changes |= (1u << FP2_RADAR_SETTINGS_GENERAL) | (1u << FP2_RADAR_SETTINGS_ZONES);
    return true;
}

static void synchronize_zones(Fp2RadarHostLink *link, const uint8_t *active) {
    size_t retained = 0;
    for (size_t i = 0; i < link->zone_count; ++i) {
        const Fp2RadarZone *zone = &link->zones[i];
        if (active[zone->id] == 0) {
            reset_zone_properties(link, zone->id);
            continue;
        }
        if (retained != i) {
            link->zones[retained] = *zone;
        }
        ++retained;
    }
    if (retained != link->zone_count) {
        link->zone_count = (uint8_t)retained;
        link->settings_changes |= (1u << FP2_RADAR_SETTINGS_GENERAL) | (1u << FP2_RADAR_SETTINGS_ZONES);
    }
}

static bool set_zone_property(Fp2RadarHostLink *link, uint16_t attribute, uint8_t id,
                              uint8_t value) {
    if (id > FP2_RADAR_MAX_ZONES) {
        return false;
    }
    if (attribute == ZONE_CLOSE_AWAY_ENABLED) {
        const uint8_t suppressed = value == 0;
        if (link->zone_close_away_suppressed[id] == suppressed) {
            return true;
        }
        link->zone_close_away_suppressed[id] = suppressed;
        const size_t index = zone_index(link, id);
        if (index < link->zone_count) {
            link->zones[index].suppress_close_away = suppressed != 0;
        }
    } else if (id != 0) {
        Fp2RadarTrackZoneRetention *retention = &link->zone_retention[id];
        uint8_t *stored = attribute == ZONE_SENSITIVITY ? &retention->type : &retention->detail;
        if (*stored == value) {
            return true;
        }
        *stored = value;
    }
    link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
    return true;
}

static bool set_special_mask(Fp2RadarHostLink *link, uint16_t attribute, const uint8_t *mask) {
    uint8_t *destination;
    Fp2RadarSettingsSlot slot;
    switch (attribute) {
        case ROOM_MASK:
            destination = link->room_mask;
            slot = FP2_RADAR_SETTINGS_ROOM;
            break;
        case TIMEOUT_MASK:
            destination = link->timeout_mask;
            slot = FP2_RADAR_SETTINGS_TIMEOUT;
            break;
        case INTERFERENCE_MASK:
            destination = link->fallback_mask;
            slot = FP2_RADAR_SETTINGS_INTERFERENCE;
            break;
        case FALL_BLIND_MASK:
            destination = link->scene_settings.fall_mask;
            slot = FP2_RADAR_SETTINGS_FALL;
            break;
        default:
            return false;
    }
    if (memcmp(destination, mask, FP2_RADAR_MASK_BYTES) == 0) {
        return true;
    }
    if (slot == FP2_RADAR_SETTINGS_TIMEOUT) {
        const uint8_t empty[FP2_RADAR_MASK_BYTES] = {0};
        const bool clearing = memcmp(mask, empty, sizeof(empty)) == 0;
        if (clearing && link->timeout_zone_mode != FP2_RADAR_TIMEOUT_ZONE_ENABLED) {
            return true;
        }
        link->timeout_zone_mode = clearing ? 0 : FP2_RADAR_TIMEOUT_ZONE_ENABLED;
        link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
    } else if (slot == FP2_RADAR_SETTINGS_FALL) {
        link->scene_settings.fall_mask_marker = FP2_RADAR_FALL_MASK_PRESENT;
        link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
    }
    memcpy(destination, mask, FP2_RADAR_MASK_BYTES);
    link->settings_changes |= 1u << slot;
    return true;
}

static void set_scalar_control(Fp2RadarHostLink *link, uint16_t attribute, uint8_t value) {
    bool changed = false;
    bool accepted = true;
    switch (attribute) {
        case MONITORING_MODE:
            changed = link->monitoring_mode != value;
            link->monitoring_mode = value;
            break;
        case POSTURE_REPORTING:
            changed = link->posture_reporting != value;
            if (changed) {
                link->posture_reporting = value;
                memset(link->last_posture, UINT8_MAX, sizeof(link->last_posture));
            }
            break;
        case MEMBER_TRACKING: {
            Fp2RadarMemberTracking *members = &link->members;
            changed = members->enabled != value;
            if (changed) {
                members->enabled = value;
                members->last_realtime = 0;
                members->last_room_peak = 0;
                memset(members->last_zone_peaks, 0, sizeof(members->last_zone_peaks));
            }
            break;
        }
        case VISIT_COUNT_ENABLED: {
            Fp2RadarVisitStatistics *stats = &link->visit_statistics;
            changed = stats->count_visits != value;
            if (changed) {
                stats->count_visits = value;
                stats->pending_visits = 0;
                memset(stats->visits, 0, sizeof(stats->visits));
                memset(stats->dwell_passes, 0, sizeof(stats->dwell_passes));
            }
            break;
        }
        case DWELL_TIME_ENABLED:
            changed = link->visit_statistics.report_dwell != value;
            link->visit_statistics.report_dwell = value;
            break;
        case PRIVACY_EXPANSION:
            accepted = value <= 3;
            if (accepted && link->expansion != 3 - value) {
                link->expansion = (uint8_t)(3 - value);
                for (size_t i = 0; i < link->zone_count; ++i) {
                    Fp2RadarZone *zone = &link->zones[i];
                    fp2_radar_expand_zone(zone->raw, zone->expanded, link->expansion);
                }
                changed = true;
            }
            break;
        case DETECTION_SENSITIVITY:
            accepted = value <= 3 && (link->sensitivity_lock != 1 ||
                                      link->scene_mode != FP2_RADAR_SCENE_NORMAL || value == 3);
            if (accepted && link->sensitivity != value) {
                link->sensitivity = value;
                changed = true;
            }
            break;
        case INSTALLATION_ORIENTATION:
            changed = link->orientation_mount != value;
            link->orientation_mount = value;
            break;
        case ROOM_PLACEMENT:
            accepted = value <= 3;
            if (accepted && link->mount != value) {
                link->mount = value;
                changed = true;
            }
            break;
        default:
            return;
    }
    if (changed) {
        link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
    }
    send_scalar(link, ACK, attribute, BYTE, accepted ? 0 : 1);
}

static void set_ai_person_detection(Fp2RadarHostLink *link, uint8_t value) {
    if (link->sensitivity_lock != value) {
        link->sensitivity_lock = value;
        link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;

        const uint8_t before = link->sensitivity;
        if (value == 1 && before != 3) {
            link->saved_sensitivity = before;
            link->sensitivity = 3;
        } else if (value == 0) {
            link->sensitivity = link->saved_sensitivity;
        }
        if (link->sensitivity != before) {
            send_scalar(link, RESPONSE, DETECTION_SENSITIVITY, BYTE, link->sensitivity);
        }
    }
    send_scalar(link, ACK, AI_PERSON_DETECTION, BYTE, 0);
}

static bool set_scene_control(Fp2RadarHostLink *link, uint16_t attribute,
                              const uint8_t *value, size_t size) {
    Fp2RadarSceneSettings *settings = &link->scene_settings;
    const uint8_t tag = value[0];
    bool changed;
    if (size == 2 && tag == BYTE && (attribute == FALL_SENSITIVITY || attribute == SLEEP_ZONE_MOUNT)) {
        uint32_t *field = attribute == FALL_SENSITIVITY ? &settings->fall_sensitivity :
                                                         &settings->sleep_zone_mount;
        changed = *field != value[1];
        *field = value[1];
    } else if (size == 5 && tag == DWORD && attribute == SLEEP_ZONE_SIZE) {
        const uint32_t dimensions = ((uint32_t)value[1] << 24) | ((uint32_t)value[2] << 16) |
                                    ((uint32_t)value[3] << 8) | value[4];
        changed = settings->sleep_zone_size != dimensions;
        settings->sleep_zone_size = dimensions;
    } else if (size == 3 && tag == WORD && attribute >= BED_HEIGHT && attribute <= FALL_DELAY) {
        const uint16_t word = (uint16_t)(((uint16_t)value[1] << 8) | value[2]);
        if (attribute == INSTALLATION_HEIGHT) {
            settings->installation_height = word;
            settings->installation_height_state = UINT8_MAX;
            changed = true;
        } else {
            uint16_t *field = attribute == BED_HEIGHT ? &settings->bed_height : &settings->fall_delay;
            changed = *field != word;
            *field = word;
        }
    } else {
        return false;
    }
    if (changed) {
        link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
    }
    send_scalar(link, ACK, attribute, BYTE, 0);
    return true;
}

static bool read_control_value(const uint8_t *payload, size_t size, uint16_t *value) {
    if (size < 4) {
        return false;
    }

    switch (payload[2]) {
        case BYTE:
            *value = payload[3];
            return true;
        case BOOLEAN:
            *value = payload[3] != 0;
            return true;
        case WORD:
        case LENGTH_PREFIXED:
        case OCTETS:
            if (size < 5) {
                return false;
            }
            *value = (uint16_t)(((uint16_t)payload[3] << 8) | payload[4]);
            return true;
        case DWORD:
            if (size < 7) {
                return false;
            }
            *value = (uint16_t)(((uint16_t)payload[5] << 8) | payload[6]);
            return true;
        default:
            return false;
    }
}

static void receive_orientation(Fp2RadarHostLink *link, uint8_t operation, uint16_t attribute,
                                const uint8_t *payload, size_t size) {
    // A query applies switch index zero to the orientation.
    const bool reset = operation == QUERY && size == 2 && attribute == SENSOR_ORIENTATION;
    uint16_t value = 0;
    if (!reset && ((operation != WRITE && operation != RESPONSE && operation != REPORT) ||
                   !read_control_value(payload, size, &value))) {
        return;
    }

    if (attribute == INSTALLATION_ANGLE) {
        link->angle_degrees = (float)value;
        link->compensate_angle = true;
    } else {
        link->orientation_scene = (uint8_t)value;
        link->orientation_scene_updated = true;
    }
    if (operation == WRITE) {
        send_scalar(link, ACK, attribute, BYTE, 0);
    }
}

static bool sleep_control(Fp2RadarHostLink *link, uint8_t operation, uint16_t attribute,
                          const uint8_t *payload, size_t size) {
    uint16_t value;
    if ((operation != WRITE && operation != RESPONSE && operation != REPORT) ||
        !read_control_value(payload, size, &value)) {
        return false;
    }

    uint8_t ack = 0;
    switch (attribute) {
        case INSTALLATION_ORIENTATION:
        case DETECTION_SENSITIVITY:
            if (operation == REPORT) {
                return false;
            }
            if (attribute == INSTALLATION_ORIENTATION && link->orientation_mount != (uint8_t)value) {
                link->orientation_mount = (uint8_t)value;
                link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
            } else if (attribute == DETECTION_SENSITIVITY && link->sensitivity != (uint8_t)value) {
                link->sensitivity = (uint8_t)value;
                link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
            }
            break;
        case TARGETS_ENABLED:
            if (operation == REPORT) {
                return false;
            }
            link->targets_enabled = (uint8_t)value == 1;
            break;
        case BACKGROUND_LEARNING:
            if (operation != WRITE) {
                return false;
            }
            link->configuring_bed = true;
            link->bed_calibration_passes = 0;
            break;
        case SLEEP_STATUS:
            if (operation != WRITE) {
                return false;
            }
            ack = 1;
            break;
        default:
            return false;
    }
    if (operation == WRITE) {
        send_scalar(link, ACK, attribute, BYTE, ack);
    }
    return true;
}

static void send_readback(Fp2RadarHostLink *link) {
    // Static: one response at a time from the application task.
    static uint8_t payload[FP2_READBACK_RESPONSE_SIZE];
    static uint8_t frame[FP2_WIRE_FRAME_OVERHEAD + FP2_READBACK_RESPONSE_SIZE];
    const size_t size = fp2_readback_response_header(payload, FP2_READBACK_ALL, FP2_READBACK_OK);
    uint8_t *data = payload + FP2_READBACK_HEADER_SIZE;
    memset(data, 0, FP2_READBACK_DATA_SIZE);
    for (uint8_t id = 1; id <= FP2_READBACK_ZONES; ++id) {
        uint8_t *zone = data + FP2_READBACK_ZONES_OFFSET + (id - 1u) * FP2_READBACK_ZONE_BYTES;
        uint8_t *state = data + FP2_READBACK_STATES_OFFSET + (id - 1u);
        const size_t index = zone_index(link, id);
        zone[1] = link->zone_retention[id].type;
        zone[2] = link->zone_retention[id].detail;
        zone[3] = link->zone_close_away_suppressed[id];
        if (index < link->zone_count) {
            zone[0] = 1;
            memcpy(zone + 4, link->zones[index].raw, FP2_RADAR_MASK_BYTES);
            *state = link->zones[index].occupied ? 2 : 1;
        }
    }
    const uint32_t scalars[FP2_READBACK_SCALAR_COUNT] = {
        link->expansion, link->sensitivity, link->orientation_mount, link->mount};
    for (size_t i = 0; i < FP2_READBACK_SCALAR_COUNT; ++i) {
        uint8_t *word = data + FP2_READBACK_SCALARS_OFFSET + 4 * i;
        word[0] = (uint8_t)(scalars[i] >> 24);
        word[1] = (uint8_t)(scalars[i] >> 16);
        word[2] = (uint8_t)(scalars[i] >> 8);
        word[3] = (uint8_t)scalars[i];
    }
    const uint8_t *maps[FP2_READBACK_MAP_COUNT] = {link->room_mask, link->timeout_mask, link->fallback_mask};
    for (size_t i = 0; i < FP2_READBACK_MAP_COUNT; ++i) {
        memcpy(data + FP2_READBACK_MAPS_OFFSET + FP2_READBACK_MASK_BYTES * i, maps[i], FP2_RADAR_MASK_BYTES);
    }
    const size_t written = fp2_wire_encode(frame, sizeof(frame), 4, RESPONSE, payload, size);
    if (written != 0 && link->write != NULL) {
        link->write(link->write_context, frame, written);
    }
}

static void receive_frame(Fp2RadarHostLink *link, uint8_t operation, const uint8_t *payload,
                          size_t size) {
    if (size < 2) {
        return;
    }
    const uint16_t attribute = (uint16_t)(((uint16_t)payload[0] << 8) | payload[1]);
    if (attribute == FP2_INSTALL_ATTRIBUTE) {
        Fp2InstallMessage message;
        if (link->install_control && operation == FP2_RELEASE_WRITE &&
            fp2_install_decode(&message, payload, size, false)) {
            const bool accepted = link->install_control(link->install_control_context, &message,
                                                        payload + FP2_INSTALL_HEADER);
            uint8_t response[FP2_INSTALL_REPLY];
            fp2_install_encode(response, sizeof(response), message);
            response[FP2_INSTALL_HEADER] = accepted ? 0 : 1;
            send_payload(link, FP2_RELEASE_RESPONSE, response, sizeof(response));
        }
        return;
    }
    if (attribute == FP2_RELEASE_ATTRIBUTE) {
        Fp2ReleaseMessage message;
        if (link->release_control && operation == FP2_RELEASE_WRITE &&
            fp2_release_decode(&message, payload, size) && message.frames == 0 &&
            link->release_control(link->release_control_context, &message)) {
            uint8_t response[FP2_RELEASE_PAYLOAD];
            fp2_release_encode(response, message);
            send_payload(link, FP2_RELEASE_RESPONSE, response, sizeof(response));
        }
        return;
    }
    if (attribute == FP2_RETIRE_ATTRIBUTE) {
        if (operation == WRITE && fp2_retire_is_request(payload, size)) {
            const bool done = link->retire_control != NULL &&
                              link->retire_control(link->retire_control_context);
            uint8_t response[FP2_RETIRE_RESPONSE_SIZE];
            fp2_retire_response(response, done ? FP2_RETIRE_DONE : FP2_RETIRE_REFUSED);
            send_payload(link, RESPONSE, response, sizeof(response));
        }
        return;
    }
    if (attribute == FP2_READBACK_ATTRIBUTE) {
        if (operation == QUERY && fp2_readback_is_request(payload, size)) {
            send_readback(link);
        }
        return;
    }
    if (attribute == INSTALLATION_ANGLE || attribute == SENSOR_ORIENTATION) {
        receive_orientation(link, operation, attribute, payload, size);
        return;
    }
    if (link->scene_mode == FP2_RADAR_SCENE_SLEEP && sleep_control(link, operation, attribute, payload, size)) {
        return;
    }
    if (operation == QUERY && size == 2) {
        if (attribute == SOFTWARE_VERSION) {
            send_scalar(link, RESPONSE, attribute, WORD, link->version);
        } else if (attribute == ROOM_PRESENCE) {
            send_scalar(link, RESPONSE, attribute, BYTE, link->room_occupied);
        } else if (attribute == WORKING_MODE) {
            send_scene_mode(link, RESPONSE);
        } else if (attribute == TEMPERATURE && link->temperature_queries != UINT8_MAX) {
            ++link->temperature_queries;
        }
        return;
    }
    if (operation != WRITE || size < 3) {
        return;
    }
    uint16_t value;
    if (attribute == TARGETS_ENABLED && size == 4 && payload[2] == BOOLEAN) {
        link->targets_enabled = payload[3] != 0;
        send_scalar(link, ACK, attribute, BYTE, 0);
    } else if (attribute == POSTURE_REPORTING && read_control_value(payload, size, &value)) {
        set_scalar_control(link, attribute, (uint8_t)value);
    } else if ((attribute == MONITORING_MODE || attribute == MEMBER_TRACKING ||
                attribute == VISIT_COUNT_ENABLED || attribute == DWELL_TIME_ENABLED) &&
               ((size == 4 && (payload[2] == BYTE || payload[2] == BOOLEAN)) ||
                (size == 5 && payload[2] == WORD) || (size == 7 && payload[2] == DWORD))) {
        const uint8_t mode = payload[2] == BOOLEAN ? (payload[3] != 0) : payload[size - 1];
        set_scalar_control(link, attribute, mode);
    } else if (attribute == WALKING_DISTANCE_ENABLED && size == 4 &&
               (payload[2] == BOOLEAN || payload[2] == BYTE)) {
        const uint8_t enabled = payload[2] == BOOLEAN ? (payload[3] != 0) : payload[3];
        if (link->walking_distance.enabled != enabled) {
            link->walking_distance.enabled = enabled;
            link->walking_distance.centimeters = 0;
            link->settings_changes |= 1u << FP2_RADAR_SETTINGS_GENERAL;
        }
        send_scalar(link, ACK, attribute, BYTE, 0);
    } else if ((attribute == BACKGROUND_LEARNING || attribute == INTERFERENCE_SURVEY) &&
               read_control_value(payload, size, &value)) {
        if (attribute == INTERFERENCE_SURVEY) {
            link->start_background_survey = true;
        } else if (link->learn_background != NULL) {
            link->learn_background(link->learn_background_context);
        } else if (link->scene_mode == FP2_RADAR_SCENE_FALL) {
            link->start_fall_calibration = true;
        }
        send_scalar(link, ACK, attribute, BYTE, 0);
    } else if (attribute == AUTOMATIC_EDGE && size == 4 && payload[2] == BOOLEAN) {
        link->start_automatic_edge = true;
        send_scalar(link, ACK, attribute, BYTE, 0);
    } else if (attribute == ZONE_MASK && size == ZONE_WRITE_SIZE && payload[2] == OCTETS &&
               payload[3] == 0 && payload[4] == 1 + FP2_RADAR_MASK_BYTES) {
        const bool accepted = set_zone(link, payload[5], payload + 6);
        send_scalar(link, ACK, attribute, BYTE, accepted ? 0 : 1);
    } else if (attribute == ZONE_ACTIVATION_LIST && size == 5 + ZONE_ACTIVATION_BYTES &&
               payload[2] == OCTETS && payload[3] == 0 && payload[4] == ZONE_ACTIVATION_BYTES) {
        synchronize_zones(link, payload + 5);
        send_scalar(link, ACK, attribute, BYTE, 0);
    } else if (attribute >= ZONE_SENSITIVITY && attribute <= ZONE_CLOSE_AWAY_ENABLED &&
               size == 5 && payload[2] == WORD) {
        const bool accepted = set_zone_property(link, attribute, payload[3], payload[4]);
        send_scalar(link, ACK, attribute, BYTE, accepted ? 0 : 1);
    } else if (size == MASK_WRITE_SIZE && payload[2] == OCTETS &&
               payload[3] == 0 && payload[4] == FP2_RADAR_MASK_BYTES &&
               set_special_mask(link, attribute, payload + 5)) {
        send_scalar(link, ACK, attribute, BYTE, 0);
    } else if (attribute == WORKING_MODE && size == 4 && payload[2] == BYTE) {
        link->requested_scene_mode = payload[3];
        link->scene_change_requested = true;
    } else if (attribute == AI_PERSON_DETECTION && size == 4 &&
               (payload[2] == BOOLEAN || payload[2] == BYTE)) {
        set_ai_person_detection(link, payload[2] == BOOLEAN ? (payload[3] != 0) : payload[3]);
    } else if (attribute == FIRMWARE_UPDATE && size == 4 && payload[2] == BOOLEAN) {
        link->update_requested = true;
    } else if (!set_scene_control(link, attribute, payload + 2, size - 2) &&
               size == 4 && payload[2] == BYTE) {
        set_scalar_control(link, attribute, payload[3]);
    }
}

void fp2_radar_host_init(Fp2RadarHostLink *link, uint16_t version, Fp2RadarHostWrite write,
                         void *context) {
    memset(link, 0, sizeof(*link));
    memset(link->last_posture, UINT8_MAX, sizeof(link->last_posture));
    link->visit_statistics.previous_zones[0] = UINT8_MAX;
    link->version = version;
    link->write = write;
    link->write_context = context;
}

void fp2_radar_host_feed(Fp2RadarHostLink *link, const uint8_t *data, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        if (link->receive_size == FP2_WIRE_MAX_FRAME) {
            --link->receive_size;
            memmove(link->receive, link->receive + 1, link->receive_size);
        }
        link->receive[link->receive_size++] = data[i];
        const Fp2WireScan scan = fp2_wire_scan(link->receive, link->receive_size);
        if (scan.length != 0) {
            const uint8_t *frame = link->receive + scan.offset;
            receive_frame(link, frame[4], frame + FP2_WIRE_HEADER_SIZE,
                          scan.length - FP2_WIRE_FRAME_OVERHEAD);
        }
        const size_t consumed = scan.offset + scan.length;
        if (consumed != 0) {
            link->receive_size -= (uint16_t)consumed;
            memmove(link->receive, link->receive + consumed, link->receive_size);
        }
    }
}

void fp2_radar_host_heartbeat(Fp2RadarHostLink *link) {
    send_scalar(link, REPORT, SOFTWARE_VERSION, WORD, link->version);
}

void fp2_radar_host_temperature(Fp2RadarHostLink *link, bool response, uint16_t value) {
    send_scalar(link, response ? RESPONSE : REPORT, TEMPERATURE, WORD, value);
}

void fp2_radar_host_working_mode(Fp2RadarHostLink *link) {
    send_scene_mode(link, REPORT);
}

void fp2_radar_host_query_angle(Fp2RadarHostLink *link) {
    const uint8_t attribute[] = {INSTALLATION_ANGLE >> 8, (uint8_t)INSTALLATION_ANGLE};
    send_payload(link, QUERY, attribute, sizeof(attribute));
}

void fp2_radar_host_query_orientation(Fp2RadarHostLink *link) {
    const uint8_t attribute[] = {SENSOR_ORIENTATION >> 8, (uint8_t)SENSOR_ORIENTATION};
    send_payload(link, QUERY, attribute, sizeof(attribute));
}

void fp2_radar_host_fall_calibration_complete(Fp2RadarHostLink *link) {
    send_scalar(link, REPORT, BACKGROUND_LEARNING, BOOLEAN, 1);
}

uint16_t fp2_radar_host_sleep_bed_threshold(const Fp2RadarHostLink *link) {
    return link->scene_settings.sleep_bed_marker == FP2_RADAR_SLEEP_BED_CALIBRATED
               ? link->scene_settings.sleep_bed_threshold : 0;
}

void fp2_radar_host_sleep_calibration_complete(Fp2RadarHostLink *link, uint16_t threshold) {
    link->scene_settings.sleep_bed_marker = FP2_RADAR_SLEEP_BED_CALIBRATED;
    send_scalar(link, REPORT, BACKGROUND_LEARNING, BOOLEAN, 1);
    link->bed_calibration_passes = SLEEP_BED_SAVE_PASS;
    link->scene_settings.sleep_bed_threshold = threshold;
}

Fp2RadarSleepCalibrationAction fp2_radar_host_sleep_calibration_tick(Fp2RadarHostLink *link) {
    if (!link->configuring_bed) {
        return FP2_RADAR_SLEEP_CALIBRATION_WAITING;
    }
    const bool save = link->bed_calibration_passes == SLEEP_BED_SAVE_PASS;
    if (++link->bed_calibration_passes == SLEEP_BED_LAST_PASS) {
        link->bed_calibration_passes = 0;
        link->configuring_bed = false;
        return FP2_RADAR_SLEEP_CALIBRATION_RESTART;
    }
    return save ? FP2_RADAR_SLEEP_CALIBRATION_SAVE : FP2_RADAR_SLEEP_CALIBRATION_WAITING;
}

void fp2_radar_host_sleep_emit(void *context, uint8_t operation, const uint8_t *payload, size_t size) {
    send_payload(context, operation, payload, size);
}

void fp2_radar_host_scene_ack(Fp2RadarHostLink *link, bool accepted) {
    send_scalar(link, ACK, WORKING_MODE, BYTE, accepted ? 0 : 1);
}

void fp2_radar_host_update_ack(Fp2RadarHostLink *link, bool accepted) {
    send_scalar(link, ACK, FIRMWARE_UPDATE, BYTE, accepted ? 0 : 1);
}

void fp2_radar_host_sleep_status(Fp2RadarHostLink *link) {
    send_scalar(link, REPORT, SLEEP_STATUS, BOOLEAN, link->sleep_enabled);
}

static void send_mask(Fp2RadarHostLink *link, uint16_t attribute,
                      const uint8_t mask[FP2_RADAR_MASK_BYTES]) {
    uint8_t payload[5 + FP2_RADAR_MASK_BYTES] = {
        (uint8_t)(attribute >> 8), (uint8_t)attribute, OCTETS, 0, FP2_RADAR_MASK_BYTES,
    };
    memcpy(payload + 5, mask, FP2_RADAR_MASK_BYTES);
    send_payload(link, REPORT, payload, sizeof(payload));
}

void fp2_radar_host_background_survey(Fp2RadarHostLink *link,
                                     const uint8_t hits[FP2_RADAR_BACKGROUND_CELLS]) {
    uint8_t mask[FP2_RADAR_MASK_BYTES] = {0};
    for (size_t cell = 0; cell < FP2_RADAR_BACKGROUND_CELLS; ++cell) {
        if (hits[cell] >= 2) {
            mask[cell / 8] |= 0x80u >> (cell % 8);
        }
    }
    send_mask(link, BACKGROUND_SURVEY, mask);
}

void fp2_radar_host_edge_candidate(Fp2RadarHostLink *link, const uint8_t mask[FP2_RADAR_MASK_BYTES]) {
    send_mask(link, EDGE_CANDIDATE, mask);
}

void fp2_radar_host_track_event(void *context, Fp2RadarTrackEvent event, uint8_t value) {
    Fp2RadarHostLink *link = context;
    switch (event) {
        case FP2_RADAR_TRACK_EVENT_MOTION:
            send_scalar(link, REPORT, MOTION_EVENT, BYTE, value);
            break;
        case FP2_RADAR_TRACK_EVENT_EMPTY_REPORT: {
            const uint8_t payload[] = {1, (uint8_t)TARGET_SNAPSHOT, OCTETS, 0, 1, 0};
            send_payload(link, REPORT, payload, sizeof(payload));
            break;
        }
        case FP2_RADAR_TRACK_EVENT_BACKGROUND_READY:
            send_scalar(link, REPORT, BACKGROUND_LEARNING, BOOLEAN, value);
            break;
    }
}

static void publish_room_presence(Fp2RadarHostLink *link, bool occupied) {
    if (occupied != link->room_occupied) {
        link->room_occupied = occupied;
        send_scalar(link, REPORT, MOTION_EVENT, BYTE, occupied ? 0 : 1);
        send_scalar(link, REPORT, ROOM_PRESENCE, BYTE, occupied);
    }
}

void fp2_radar_host_fall_release_track(Fp2RadarHostLink *link) {
    publish_room_presence(link, false);
}

static void publish_target_snapshot(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks, size_t count) {
    uint8_t payload[TARGET_PAYLOAD_SIZE] = {1, (uint8_t)TARGET_SNAPSHOT, OCTETS, 0, 0};
    const size_t body = fp2_radar_target_body(payload + 5, sizeof(payload) - 5, tracks, count,
                                              link->scene_mode);
    payload[3] = (uint8_t)(body >> 8);
    payload[4] = (uint8_t)body;
    send_payload(link, REPORT, payload, 5 + body);
}

static void publish_walking_distance(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks,
                                     size_t count, const bool *eligible, uint32_t period) {
    Fp2RadarWalkingDistance *distance = &link->walking_distance;
    if (distance->enabled != 1) {
        memset(distance->position, 0, sizeof(distance->position));
        distance->passes = 0;
        return;
    }

    uint16_t present = 0;
    for (size_t i = 0; i < count; ++i) {
        const Fp2RadarTrack *track = &tracks[i];
        if (track->id >= FP2_RADAR_TRACK_SLOTS || (eligible && !eligible[track->id])) {
            continue;
        }
        present |= 1u << track->id;
        float *position = distance->position[track->id];
        // A zero room Y marks a slot without a previous position.
        if (position[1] != 0.0f) {
            const float dx = track->x - position[0];
            const float dy = track->y - position[1];
            const double centimeters = 100.0 * sqrt((double)(dy * dy + dx * dx));
            if (!(centimeters >= 100.0)) {
                continue;
            }
            distance->centimeters += centimeters >= UINT32_MAX ? UINT32_MAX : (uint32_t)centimeters;
        }
        position[0] = track->x;
        position[1] = track->y;
    }
    for (size_t id = 0; id < FP2_RADAR_TRACK_SLOTS; ++id) {
        if ((present & (1u << id)) == 0) {
            distance->position[id][0] = 0.0f;
            distance->position[id][1] = 0.0f;
        }
    }

    if (++distance->passes >= period) {
        distance->passes = 0;
        const uint32_t total = distance->centimeters;
        if (total != 0) {
            const uint8_t payload[] = {
                WALKING_DISTANCE_TOTAL >> 8, (uint8_t)WALKING_DISTANCE_TOTAL, DWORD,
                (uint8_t)(total >> 24), (uint8_t)(total >> 16), (uint8_t)(total >> 8), (uint8_t)total,
            };
            send_payload(link, REPORT, payload, sizeof(payload));
            distance->centimeters = 0;
        }
    }
}

static void publish_members(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks, size_t count) {
    Fp2RadarMemberTracking *members = &link->members;
    ++members->realtime_passes;
    ++members->peak_passes;
    if (members->enabled != 1) {
        memset(members->peaks, 0, sizeof(members->peaks));
        return;
    }

    if ((link->targets_enabled || (count == 0 && members->last_realtime != 0)) &&
        (members->realtime_passes >= REALTIME_PEOPLE_PASSES || count == 0)) {
        members->realtime_passes = 0;
        if (members->last_realtime != count) {
            members->last_realtime = (uint16_t)count;
            send_scalar(link, REPORT, REALTIME_PEOPLE, DWORD, (uint32_t)count);
        }
    }
    if (members->peak_passes >= PEAK_PEOPLE_PASSES) {
        members->peak_passes = 0;
        if (members->last_room_peak != members->peaks[0]) {
            members->last_room_peak = members->peaks[0];
            send_scalar(link, REPORT, PEAK_PEOPLE, DWORD, members->last_room_peak);
        }
        for (size_t i = 0; i < link->zone_count; ++i) {
            const uint8_t id = link->zones[i].id;
            const uint8_t peak = members->peaks[id];
            if (members->last_zone_peaks[id] != peak) {
                members->last_zone_peaks[id] = peak;
                send_scalar(link, REPORT, ZONE_PEAK_PEOPLE, WORD, ((uint16_t)id << 8) | peak);
            }
        }
        // The preceding window is published and cleared on this frame.
        memset(members->peaks, 0, sizeof(members->peaks));
        return;
    }

    uint8_t per_zone[FP2_RADAR_MAX_ZONES + 1] = {(uint8_t)count};
    for (size_t i = 0; i < count; ++i) {
        const uint8_t zone = tracks[i].zone;
        if (zone > 0 && zone <= FP2_RADAR_MAX_ZONES) {
            ++per_zone[zone];
        }
    }
    for (size_t id = 0; id <= FP2_RADAR_MAX_ZONES; ++id) {
        if (members->peaks[id] < per_zone[id]) {
            members->peaks[id] = per_zone[id];
        }
    }
}

static void publish_posture(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks, size_t count) {
    if (link->posture_reporting != 1) {
        return;
    }

    uint16_t present = 0;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t id = tracks[i].id;
        const uint8_t pose = tracks[i].pose;
        present |= 1u << id;
        // A pose above INT8_MAX is reported on every frame, changed or not.
        if (pose != link->last_posture[id] || pose > INT8_MAX) {
            link->last_posture[id] = pose;
            send_scalar(link, REPORT, TARGET_POSTURE, WORD, ((uint16_t)id << 8) | pose);
        }
    }
    for (size_t id = 0; id < FP2_RADAR_TRACK_SLOTS; ++id) {
        if ((present & (1u << id)) == 0) {
            link->last_posture[id] = UINT8_MAX;
        }
    }
}

static void publish_zone_visits(Fp2RadarHostLink *link, uint8_t zone) {
    Fp2RadarVisitStatistics *stats = &link->visit_statistics;
    const uint16_t visits = stats->visits[zone];
    const uint32_t passes = stats->dwell_passes[zone];
    if (visits == 0 && passes == 0) {
        return;
    }

    const uint16_t count = stats->count_visits == 1 ? visits : 0;
    const uint32_t dwell = stats->report_dwell == 1 ? (uint32_t)(0.15 * (double)(float)passes + 0.5) : 0;
    const uint8_t payload[] = {
        VISIT_STATISTICS >> 8, (uint8_t)VISIT_STATISTICS, OCTETS, 0, 7,
        zone, (uint8_t)(count >> 8), (uint8_t)count,
        (uint8_t)(dwell >> 24), (uint8_t)(dwell >> 16), (uint8_t)(dwell >> 8), (uint8_t)dwell,
    };
    send_payload(link, REPORT, payload, sizeof(payload));
    stats->visits[zone] = 0;
    stats->dwell_passes[zone] = 0;
}

static void publish_visits(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks, size_t count) {
    Fp2RadarVisitStatistics *stats = &link->visit_statistics;
    uint8_t current_zones[FP2_RADAR_TRACK_SLOTS];
    memset(current_zones, UINT8_MAX, sizeof(current_zones));
    for (size_t i = 0; i < count; ++i) {
        const uint8_t id = tracks[i].id;
        const uint8_t zone = tracks[i].zone;
        if (zone > FP2_RADAR_MAX_ZONES) {
            continue;
        }
        current_zones[id] = zone;
        // Credit both the room and the assigned zone, even when both are zero.
        ++stats->dwell_passes[0];
        ++stats->dwell_passes[zone];
        if (stats->previous_zones[id] == UINT8_MAX) {
            ++stats->pending_visits;
            ++stats->visits[0];
        }
        if (zone != 0 && zone != stats->previous_zones[id]) {
            ++stats->visits[zone];
        }
    }
    memcpy(stats->previous_zones, current_zones, sizeof(current_zones));
    ++stats->window_passes;
    ++stats->visit_report_passes;

    const bool window_due = stats->window_passes >= VISIT_STATISTICS_PASSES;
    if (stats->count_visits == 1) {
        const bool fast_report_due = link->targets_enabled && stats->visit_report_passes >= VISIT_TOTAL_REPORT_PASSES;
        if (fast_report_due) {
            stats->visit_report_passes = 0;
        }
        if (stats->pending_visits != 0 && (fast_report_due || (!link->targets_enabled && window_due))) {
            send_scalar(link, REPORT, VISITS_SINCE_REPORT, DWORD, stats->pending_visits);
            stats->pending_visits = 0;
        }
    }
    if (window_due && (stats->count_visits == 1 || stats->report_dwell == 1)) {
        stats->window_passes = 0;
        publish_zone_visits(link, 0);
        for (size_t i = 0; i < link->zone_count; ++i) {
            publish_zone_visits(link, link->zones[i].id);
        }
    }
}

bool fp2_radar_host_frame_report(Fp2RadarHostLink *link, const Fp2RadarTrackReport *report) {
    if (!fp2_radar_valid_tracks(report->tracks, report->count)) {
        return false;
    }
    Fp2RadarTrack resolved[FP2_RADAR_TRACK_SLOTS];
    uint16_t present = 0;
    for (size_t i = 0; i < report->count; ++i) {
        resolved[i] = report->tracks[i];
        const uint8_t id = resolved[i].id;
        present |= 1u << id;
        fp2_radar_resolve_fall_zone(link->zones, link->zone_count, link->mount,
                                    &resolved[i], &link->normal_previous_zones[id],
                                    report->position_status[i] == 1);
    }
    for (size_t id = 0; id < FP2_RADAR_TRACK_SLOTS; ++id) {
        if ((present & (1u << id)) == 0) {
            link->normal_previous_zones[id] = UINT8_MAX;
        }
    }
    return fp2_radar_host_tracks(link, resolved, report->count);
}

bool fp2_radar_host_tracks(Fp2RadarHostLink *link, const Fp2RadarTrack *tracks, size_t count) {
    if (!fp2_radar_valid_tracks(tracks, count)) {
        return false;
    }
    const bool due = fp2_radar_target_report_due(&link->report_clock, link->targets_enabled, (uint16_t)count);
    bool moving = false;
    for (size_t i = 0; i < count && link->targets_enabled; ++i) {
        const Fp2RadarTrack *t = &tracks[i];
        if (t->status == 0 && t->vx * t->vx + t->vy * t->vy >= 0.3f * 0.3f) {
            moving = true;
            break;
        }
    }
    // Send one last frame on stopping so clients can clear the arrow immediately.
    if (due || (link->targets_enabled && count && (moving || link->sent_motion))) {
        publish_target_snapshot(link, tracks, count);
    }
    link->sent_motion = moving;
    if (!fp2_radar_update_zones(&link->occupancy, link->zones, link->zone_count, tracks, count,
                                link->mount, send_zone_report, link)) {
        return false;
    }
    Fp2RadarTrack eligible[FP2_RADAR_TRACK_SLOTS];
    count = fp2_radar_copy_eligible(&link->occupancy, tracks, count, eligible);
    tracks = eligible;
    publish_room_presence(link, count != 0);
    if (link->background_reset_pending) {
        link->background_reset_pending = false;
        send_scalar(link, REPORT, MOTION_EVENT, BYTE, 1);
        if (link->scene_mode == FP2_RADAR_SCENE_NORMAL) {
            fp2_radar_host_track_event(link, FP2_RADAR_TRACK_EVENT_EMPTY_REPORT, 0);
        }
        link->room_occupied = false;
        send_scalar(link, REPORT, ROOM_PRESENCE, BYTE, 0);
    }
    publish_posture(link, tracks, count);
    publish_visits(link, tracks, count);
    publish_members(link, tracks, count);
    publish_walking_distance(link, tracks, count, link->occupancy.eligible, NORMAL_WALK_REPORT_PASSES);
    return true;
}

void fp2_radar_host_fall_frame(Fp2RadarHostLink *link, Fp2RadarFallStatus *reported_alarm,
                               const Fp2RadarFallReport *report, bool release_track) {
    const bool occupied = report != NULL;
    const bool departing = link->room_occupied && !occupied;
    publish_room_presence(link, occupied);
    if (departing && !release_track) {
        fp2_radar_host_track_event(link, FP2_RADAR_TRACK_EVENT_EMPTY_REPORT, 0);
    }

    Fp2RadarFallStatus alarm = FP2_RADAR_FALL_CLEAR;
    const bool send_snapshot = fp2_radar_target_report_due(&link->report_clock, link->targets_enabled, occupied);
    Fp2RadarTrack target;
    if (report) {
        const bool same_slot = link->fall_target_present && link->fall_previous_target.id == report->target.id;
        target = report->held && same_slot ? link->fall_previous_target : report->target;
        if (!same_slot) {
            link->fall_previous_zone = 0;
        }
        // Classify in room coordinates; the UART report uses sensor coordinates.
        target.y += 5.0f;
        fp2_radar_resolve_fall_zone(link->zones, link->zone_count, link->mount,
                                    &target, &link->fall_previous_zone, report->edge_adjustment);
        target.y -= 5.0f;
        if (send_snapshot) {
            publish_target_snapshot(link, &target, 1);
        }
        // The occupancy pass uses the coordinates after the snapshot conversion.
        target.y += 5.0f;
    } else {
        link->fall_previous_zone = 0;
    }
    link->fall_target_present = occupied;
    fp2_radar_update_fall_zones(&link->occupancy, link->zones, link->zone_count,
                                 occupied ? &target : NULL, link->mount, send_zone_report, link);
    publish_walking_distance(link, occupied ? &target : NULL, occupied, NULL, FALL_WALK_REPORT_PASSES);
    if (occupied) {
        if (!fp2_radar_zone_contains(link->scene_settings.fall_mask, 0, target.x, target.y)) {
            alarm = report->alarm;
        }
        target.y -= 5.0f;
        link->fall_previous_target = target;
    }
    if (*reported_alarm != alarm) {
        *reported_alarm = alarm;
        send_scalar(link, REPORT, FALL_EVENT, BYTE, alarm);
    }
}

void fp2_radar_host_fall_tick(Fp2RadarHostLink *link, Fp2RadarFallHostClock *clock,
                              const Fp2RadarFallReport *report, bool release_track) {
    if (release_track) {
        fp2_radar_host_fall_release_track(link);
    }
    if (++clock->frames % 10 == 0) {
        fp2_radar_host_heartbeat(link);
    }
    if (clock->frames >= 100) {
        fp2_radar_host_fall_frame(link, &clock->reported_alarm, report, release_track);
    }
}
