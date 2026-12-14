#include "mss_settings.h"

enum {
    MONITORING_MODE = 0xa0,
    ZONE_EXPANSION = 0xa4,
    SENSITIVITY = 0xb4,
    TARGET_REPORTING = 0xb8,
    ZONE_ACTIVE = 0x354,
    SCENE_MODE = 0x4f8,
    ORIENTATION_ANGLE = 0x508,
    ORIENTATION_MOUNT = 0x510,
    FALL_SENSITIVITY = 0x514,
    ORIENTATION_SCENE = 0x5b8,
    ZONE_SENSITIVITY = 0x5bc,
    LEARNED_BACKGROUND = 0x5e0,
    LEARNED_BACKGROUND_FLAG = 0xae0,
    ZONE_TYPE = 0xae1,
    SUPPRESS_CLOSE_AWAY = 0xb01,
    FALL_PRESENCE_BINS = 0xb21,
    SLEEP_ENABLED = 0xb6c,
    POSTURE_REPORTING = 0xb70,
    VISIT_COUNT_ENABLED = 0xb74,
    MEMBER_TRACKING = 0xb80,
    SENSITIVITY_LOCK = 0xb81,
    LAST_REALTIME_PEOPLE = 0xb82,
    LAST_PEAK_PEOPLE = 0xb84,
    PENDING_VISITS = 0xb86,
    FALL_MASK_MARKER = 0xb8c,
    FALL_DELAY = 0xb90,
    BED_HEIGHT = 0xb92,
    SLEEP_ZONE_MOUNT = 0xb94,
    SLEEP_ZONE_SIZE = 0xb98,
    PLACEMENT = 0xb9c,
    DWELL_TIME_ENABLED = 0xba0,
    WALKING_DISTANCE_ENABLED = 0xba1,
    WALKING_DISTANCE_TOTAL = 0xba4,
    FALL_PRESENCE_MARKER = 0xba8,
    FALL_PRESENCE_LEVEL = 0xba9,
    SLEEP_BED_MARKER = 0xbab,
    SLEEP_BED_THRESHOLD = 0xbac,
    SAVED_SENSITIVITY = 0xbae,
    INSTALLATION_HEIGHT = 0xbb0,
    INSTALLATION_HEIGHT_STATE = 0xbb2,
    TIMEOUT_ZONE_MODE = 0xbb4,
    DEFAULT_FALL_DELAY = 20,
    DEFAULT_BED_HEIGHT = 40,
    DEFAULT_SLEEP_ZONE_SIZE = 0x00c800c8,
    DEFAULT_INSTALLATION_HEIGHT = 220,
    FALL_PRESENCE_PRESENT = 0xa5,
};

static uint16_t read_le16(const uint8_t *bytes) {
    return (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
}

static uint32_t read_le32(const uint8_t *bytes) {
    return read_le16(bytes) | ((uint32_t)read_le16(bytes + 2) << 16);
}

static void write_le16(uint8_t *bytes, uint16_t value) {
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static void write_le32(uint8_t *bytes, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        bytes[i] = (uint8_t)(value >> (8 * i));
    }
}

static bool crc_valid(const uint8_t *bytes, size_t body_size) {
    const uint16_t crc = fp2_wire_crc16(bytes, body_size);
    return bytes[body_size] == (uint8_t)(crc >> 8) &&
           bytes[body_size + 1] == (uint8_t)crc;
}

static void write_record_crc(Fp2MssSettingsRecord record) {
    const size_t body_size = record.size - FP2_MSS_SETTINGS_CRC_BYTES;
    const uint16_t crc = fp2_wire_crc16(record.bytes, body_size);
    record.bytes[body_size] = (uint8_t)(crc >> 8);
    record.bytes[body_size + 1] = (uint8_t)crc;
}

bool fp2_mss_has_saved_fall_mask(const Fp2MssSettingsRecords *records) {
    return read_le16(records->general + FALL_MASK_MARKER) == FP2_RADAR_FALL_MASK_PRESENT &&
           crc_valid(records->general, FP2_MSS_SETTINGS_BYTES);
}

bool fp2_mss_default_normal_records(Fp2MssSettingsRecords *records) {
    uint8_t *general = records->general;
    if (crc_valid(general, FP2_MSS_SETTINGS_BYTES)) return false;
    general[0x18] = 3;
    general[0x19] = 100;
    write_le32(general + 0x9c, 0);
    write_le32(general + MONITORING_MODE, 0);
    write_le32(general + ZONE_EXPANSION, 2);
    write_le32(general + SENSITIVITY, 3);
    write_le32(general + 0x1bc, 0);
    write_le32(general + 0x1c0, 0);
    write_le32(general + 0x1c4, 0);
    write_le32(general + 0x1c8, 32);
    for (unsigned i = 0; i < 32; ++i) {
        write_le32(general + 0x1d4 + 12 * i, i);
        general[ZONE_ACTIVE + i] = 0;
        general[ZONE_SENSITIVITY + i] = 3;
        general[ZONE_TYPE + i] = 0;
        general[SUPPRESS_CLOSE_AWAY + i] = 0;
    }
    write_le32(general + 0x4f4, 30);
    write_le32(general + SCENE_MODE, FP2_RADAR_SCENE_NORMAL);
    general[0x50c] = 0;
    write_le32(general + ORIENTATION_MOUNT, 2);
    write_le32(general + FALL_SENSITIVITY, 1);
    general[0x588] = 0;
    write_le32(general + ORIENTATION_SCENE, 3);
    memset(general + LEARNED_BACKGROUND, 0, FP2_RADAR_BACKGROUND_CELLS * 4);
    general[LEARNED_BACKGROUND_FLAG] = 0;
    write_le32(general + SLEEP_ENABLED, 0);
    write_le32(general + POSTURE_REPORTING, 0);
    write_le32(general + VISIT_COUNT_ENABLED, 0);
    write_le32(general + 0xb7c, 0);
    general[MEMBER_TRACKING] = 0;
    general[SENSITIVITY_LOCK] = 0;
    write_le32(general + 0xb88, 0);
    write_le16(general + FALL_DELAY, DEFAULT_FALL_DELAY);
    write_le16(general + BED_HEIGHT, DEFAULT_BED_HEIGHT);
    write_le32(general + SLEEP_ZONE_MOUNT, 0);
    write_le32(general + SLEEP_ZONE_SIZE, DEFAULT_SLEEP_ZONE_SIZE);
    write_le32(general + PLACEMENT, 0);
    general[FALL_PRESENCE_MARKER] = 0;
    general[SAVED_SENSITIVITY] = 3;
    write_le16(general + INSTALLATION_HEIGHT, DEFAULT_INSTALLATION_HEIGHT);
    write_le16(general + INSTALLATION_HEIGHT_STATE, 0);
    general[TIMEOUT_ZONE_MODE] = 0;
    memset(records->zones, 0, FP2_MSS_ZONE_MASKS_BYTES);
    memset(records->room, 0, FP2_RADAR_MASK_BYTES);
    memset(records->timeout, 0, FP2_RADAR_MASK_BYTES);
    memset(records->fallback, 0, FP2_RADAR_MASK_BYTES);
    memset(records->fall, 0, FP2_RADAR_MASK_BYTES);
    const Fp2RadarSettingsSlot slots[] = {FP2_RADAR_SETTINGS_GENERAL, FP2_RADAR_SETTINGS_ZONES,
        FP2_RADAR_SETTINGS_ROOM, FP2_RADAR_SETTINGS_TIMEOUT, FP2_RADAR_SETTINGS_INTERFERENCE,
        FP2_RADAR_SETTINGS_FALL};
    for (size_t i = 0; i < sizeof(slots) / sizeof(slots[0]); ++i) {
        write_record_crc(fp2_mss_settings_record(records, slots[i]));
    }
    return true;
}

static void restore_scene_settings(Fp2RadarSceneSettings *settings,
                                   const Fp2MssSettingsRecords *records) {
    const uint8_t *general = records->general;
    const uint32_t mount = read_le32(general + SLEEP_ZONE_MOUNT);
    const uint32_t size = read_le32(general + SLEEP_ZONE_SIZE);
    const uint16_t bed_height = read_le16(general + BED_HEIGHT);
    const uint16_t installation_height = read_le16(general + INSTALLATION_HEIGHT);
    const uint16_t fall_delay = read_le16(general + FALL_DELAY);
    settings->fall_sensitivity = read_le32(general + FALL_SENSITIVITY);
    settings->fall_mask_marker = read_le16(general + FALL_MASK_MARKER);
    settings->fall_delay = fall_delay <= 600 ? fall_delay : DEFAULT_FALL_DELAY;
    settings->bed_height = bed_height <= 150 ? bed_height : DEFAULT_BED_HEIGHT;
    settings->sleep_zone_mount = mount <= 3 ? mount : 0;
    settings->sleep_zone_size = size != 0 && size != UINT32_MAX ? size : DEFAULT_SLEEP_ZONE_SIZE;
    settings->installation_height = installation_height >= 150 && installation_height <= 400 ?
                                    installation_height : DEFAULT_INSTALLATION_HEIGHT;
    settings->installation_height_state = read_le16(general + INSTALLATION_HEIGHT_STATE);
    settings->sleep_bed_marker = general[SLEEP_BED_MARKER];
    settings->sleep_bed_threshold = read_le16(general + SLEEP_BED_THRESHOLD);
    if (settings->fall_mask_marker == FP2_RADAR_FALL_MASK_PRESENT) {
        memcpy(settings->fall_mask, records->fall, sizeof(settings->fall_mask));
    }
}

void fp2_mss_restore_settings(Fp2MssBootSettings *settings, Fp2RadarHostLink *host,
                              Fp2RadarFrameConfig *config, const Fp2MssSettingsRecords *records) {
    *settings = (Fp2MssBootSettings){0};
    host->scene_mode = FP2_RADAR_SCENE_NORMAL;
    host->monitoring_mode = 0;
    host->expansion = 2;
    host->sensitivity = 3;
    host->sensitivity_lock = 0;
    host->saved_sensitivity = 3;
    host->orientation_mount = 2;
    host->orientation_scene = 3;
    host->angle_degrees = 0.0f;
    host->compensate_angle = false;
    host->orientation_scene_updated = false;
    host->posture_reporting = 0;
    host->members = (Fp2RadarMemberTracking){0};
    host->visit_statistics = (Fp2RadarVisitStatistics){.previous_zones = {UINT8_MAX}};
    host->walking_distance = (Fp2RadarWalkingDistance){0};
    host->scene_settings = (Fp2RadarSceneSettings){
        .fall_sensitivity = 1,
        .fall_delay = DEFAULT_FALL_DELAY,
        .bed_height = DEFAULT_BED_HEIGHT,
        .sleep_zone_size = DEFAULT_SLEEP_ZONE_SIZE,
        .installation_height = DEFAULT_INSTALLATION_HEIGHT,
    };
    for (size_t id = 1; id <= FP2_RADAR_MAX_ZONES; ++id) {
        host->zone_retention[id].type = 3;
    }
    config->orientation.mount = host->orientation_mount;
    config->orientation.scene = host->orientation_scene;
    config->orientation.angle_degrees = host->angle_degrees;
    config->orientation.compensate_angle = false;
    config->room.zones = host->zones;
    config->room.room_mask = host->room_mask;
    config->room.timeout_mask = host->timeout_mask;
    config->room.fallback_mask = host->fallback_mask;
    if (!records) {
        return;
    }

    const uint8_t *general = records->general;
    if (!crc_valid(general, FP2_MSS_SETTINGS_BYTES)) {
        return;
    }
    settings->has_general = true;
    if (general[FALL_PRESENCE_MARKER] == FALL_PRESENCE_PRESENT) {
        Fp2RadarFallPresenceBaseline *baseline = &settings->fall_presence_baseline;
        memcpy(baseline->bins, general + FALL_PRESENCE_BINS, sizeof(baseline->bins));
        baseline->level = general[FALL_PRESENCE_LEVEL];
        settings->has_fall_presence_baseline = true;
    }
    restore_scene_settings(&host->scene_settings, records);

    const uint32_t placement = read_le32(general + PLACEMENT);
    host->mount = placement <= 3 ? (uint8_t)placement : 0;
    host->monitoring_mode = read_le32(general + MONITORING_MODE);
    const uint32_t expansion = read_le32(general + ZONE_EXPANSION);
    // At ten the expansion already reaches the entire 20-row grid.
    host->expansion = expansion <= 10 ? (uint8_t)expansion : 10;
    host->sensitivity = general[SENSITIVITY];
    host->sensitivity_lock = general[SENSITIVITY_LOCK] == 1;
    const uint8_t previous = general[SAVED_SENSITIVITY];
    host->saved_sensitivity = previous >= 1 && previous <= 3 ? previous : host->sensitivity;
    host->scene_mode = general[SCENE_MODE];
    host->sleep_enabled = read_le32(general + SLEEP_ENABLED) == 1;
    host->posture_reporting = read_le32(general + POSTURE_REPORTING) == 1;
    host->visit_statistics.count_visits = read_le32(general + VISIT_COUNT_ENABLED) == 1;
    host->visit_statistics.report_dwell = general[DWELL_TIME_ENABLED];
    host->visit_statistics.pending_visits = read_le16(general + PENDING_VISITS);
    host->members.enabled = general[MEMBER_TRACKING] == 1;
    host->members.last_realtime = read_le16(general + LAST_REALTIME_PEOPLE);
    host->members.last_room_peak = read_le16(general + LAST_PEAK_PEOPLE);
    host->orientation_mount = read_le32(general + ORIENTATION_MOUNT);
    host->orientation_scene = read_le32(general + ORIENTATION_SCENE);
    const uint32_t angle_bits = read_le32(general + ORIENTATION_ANGLE);
    memcpy(&host->angle_degrees, &angle_bits, sizeof(angle_bits));
    host->walking_distance.enabled = general[WALKING_DISTANCE_ENABLED];
    config->room.placement = host->mount;
    config->orientation.mount = host->orientation_mount;
    config->orientation.scene = host->orientation_scene;
    config->orientation.angle_degrees = host->angle_degrees;

    // The mask records are independent: use them even after one reported a
    // checksum error, provided the general record was valid.
    memcpy(host->room_mask, records->room, sizeof(host->room_mask));
    memcpy(host->timeout_mask, records->timeout, sizeof(host->timeout_mask));
    memcpy(host->fallback_mask, records->fallback, sizeof(host->fallback_mask));
    const uint8_t timeout_zone_mode = general[TIMEOUT_ZONE_MODE];
    if (timeout_zone_mode >= FP2_RADAR_TIMEOUT_ZONE_ENABLED &&
        timeout_zone_mode <= FP2_RADAR_TIMEOUT_ZONE_ENABLED + 2) {
        host->timeout_zone_mode = timeout_zone_mode;
    } else {
        const uint8_t empty[FP2_RADAR_MASK_BYTES] = {0};
        if (memcmp(host->timeout_mask, empty, sizeof(empty)) != 0) {
            host->timeout_zone_mode = FP2_RADAR_TIMEOUT_ZONE_ENABLED;
        }
    }
    memcpy(host->zone_close_away_suppressed, general + SUPPRESS_CLOSE_AWAY,
           sizeof(host->zone_close_away_suppressed));
    for (uint8_t id = 1; id <= FP2_RADAR_MAX_ZONES; ++id) {
        host->zone_retention[id] = (Fp2RadarTrackZoneRetention){
            .type = general[ZONE_SENSITIVITY + id], .detail = general[ZONE_TYPE + id],
        };
        if (general[ZONE_ACTIVE + id] == 0) {
            continue;
        }
        Fp2RadarZone *zone = &host->zones[host->zone_count++];
        zone->id = id;
        zone->suppress_close_away = host->zone_close_away_suppressed[id] != 0;
        memcpy(zone->raw, records->zones + id * FP2_RADAR_MASK_BYTES, sizeof(zone->raw));
        fp2_radar_expand_zone(zone->raw, zone->expanded, host->expansion);
    }
    config->room.zone_count = host->zone_count;
    settings->has_background = general[LEARNED_BACKGROUND_FLAG] == UINT8_MAX;
    if (settings->has_background) {
        const uint8_t *cell = general + LEARNED_BACKGROUND;
        for (size_t i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i, cell += 4) {
            settings->background[i] = (Fp2RadarBackgroundCell){
                .strength = read_le16(cell), .counts = cell[2], .reserved = cell[3],
            };
        }
    }
}

Fp2MssSettingsRecord fp2_mss_settings_record(Fp2MssSettingsRecords *records, Fp2RadarSettingsSlot slot) {
    const Fp2MssSettingsRecord views[] = {
        [FP2_RADAR_SETTINGS_GENERAL] = {records->general, sizeof(records->general), FP2_MSS_SETTINGS_ADDRESS},
        [FP2_RADAR_SETTINGS_ZONES] = {records->zones, sizeof(records->zones), FP2_MSS_ZONE_MASKS_ADDRESS},
        [FP2_RADAR_SETTINGS_TIMEOUT] = {records->timeout, sizeof(records->timeout), FP2_MSS_TIMEOUT_MASK_ADDRESS},
        [FP2_RADAR_SETTINGS_INTERFERENCE] = {records->fallback, sizeof(records->fallback), FP2_MSS_FALLBACK_MASK_ADDRESS},
        [FP2_RADAR_SETTINGS_ROOM] = {records->room, sizeof(records->room), FP2_MSS_ROOM_MASK_ADDRESS},
        [FP2_RADAR_SETTINGS_FALL] = {records->fall, sizeof(records->fall), FP2_MSS_FALL_MASK_ADDRESS},
        [FP2_RADAR_SETTINGS_BOOT_SELECTOR] = {records->boot_selector, sizeof(records->boot_selector),
                                             FP2_MSS_BOOT_SELECTOR_ADDRESS},
    };
    if ((unsigned)slot >= FP2_RADAR_SETTINGS_RECORDS) {
        return (Fp2MssSettingsRecord){0};
    }
    return views[slot];
}

void fp2_mss_encode_update_selector(Fp2MssSettingsRecords *records, bool requested) {
    uint8_t *selector = records->boot_selector;
    selector[0] = 0xaa;
    selector[1] = requested;
    selector[5] = requested;
    selector[15] = 0x55;
    write_record_crc(fp2_mss_settings_record(records, FP2_RADAR_SETTINGS_BOOT_SELECTOR));
}

static void encode_general(uint8_t *general, const Fp2RadarHostLink *host,
                            const Fp2MssBootSettings *settings, const Fp2RadarFrameConfig *config) {
    if (!crc_valid(general, FP2_MSS_SETTINGS_BYTES)) {
        memset(general, 0, FP2_MSS_SETTINGS_BYTES);
        general[0x18] = 3;
        general[0x19] = 100;
        general[0x4f4] = FP2_RADAR_MAX_ZONES;
        memset(general + ZONE_SENSITIVITY, 3, 32);
    }
    write_le32(general + MONITORING_MODE, host->monitoring_mode);
    write_le32(general + ZONE_EXPANSION, host->expansion);
    write_le32(general + PLACEMENT, host->mount);
    write_le32(general + ORIENTATION_MOUNT, host->orientation_mount);
    if (host->compensate_angle || host->scene_mode == FP2_RADAR_SCENE_SLEEP) {
        uint32_t angle_bits;
        memcpy(&angle_bits, &host->angle_degrees, sizeof(angle_bits));
        write_le32(general + ORIENTATION_ANGLE, angle_bits);
    }
    write_le32(general + ORIENTATION_SCENE, host->orientation_scene_updated
                                          ? host->orientation_scene : config->orientation.scene);
    write_le32(general + TARGET_REPORTING, host->targets_enabled);
    write_le32(general + SCENE_MODE, host->scene_mode);
    write_le32(general + SLEEP_ENABLED, host->sleep_enabled);
    write_le32(general + POSTURE_REPORTING, host->posture_reporting);
    write_le32(general + VISIT_COUNT_ENABLED, host->visit_statistics.count_visits);
    general[DWELL_TIME_ENABLED] = host->visit_statistics.report_dwell;
    write_le16(general + PENDING_VISITS, host->visit_statistics.pending_visits);
    general[MEMBER_TRACKING] = host->members.enabled;
    write_le16(general + LAST_REALTIME_PEOPLE, host->members.last_realtime);
    write_le16(general + LAST_PEAK_PEOPLE, host->members.last_room_peak);
    const Fp2RadarSceneSettings *scene = &host->scene_settings;
    write_le32(general + FALL_SENSITIVITY, scene->fall_sensitivity);
    write_le16(general + FALL_MASK_MARKER, scene->fall_mask_marker);
    write_le16(general + FALL_DELAY, scene->fall_delay);
    write_le16(general + BED_HEIGHT, scene->bed_height);
    write_le32(general + SLEEP_ZONE_MOUNT, scene->sleep_zone_mount);
    write_le32(general + SLEEP_ZONE_SIZE, scene->sleep_zone_size);
    general[SLEEP_BED_MARKER] = scene->sleep_bed_marker;
    write_le16(general + SLEEP_BED_THRESHOLD, scene->sleep_bed_threshold);
    general[WALKING_DISTANCE_ENABLED] = host->walking_distance.enabled;
    write_le32(general + WALKING_DISTANCE_TOTAL, host->walking_distance.centimeters);
    write_le16(general + INSTALLATION_HEIGHT, scene->installation_height);
    write_le16(general + INSTALLATION_HEIGHT_STATE, scene->installation_height_state);
    if (host->scene_mode == FP2_RADAR_SCENE_SLEEP) {
        write_le32(general + SENSITIVITY, host->sensitivity);
    } else {
        general[SENSITIVITY] = host->sensitivity;
    }
    general[SENSITIVITY_LOCK] = host->sensitivity_lock;
    general[SAVED_SENSITIVITY] = host->saved_sensitivity;
    general[TIMEOUT_ZONE_MODE] = host->timeout_zone_mode;
    memcpy(general + SUPPRESS_CLOSE_AWAY, host->zone_close_away_suppressed,
           sizeof(host->zone_close_away_suppressed));
    for (size_t id = 1; id <= FP2_RADAR_MAX_ZONES; ++id) {
        general[ZONE_ACTIVE + id] = 0;
        general[ZONE_SENSITIVITY + id] = host->zone_retention[id].type;
        general[ZONE_TYPE + id] = host->zone_retention[id].detail;
    }
    for (size_t i = 0; i < host->zone_count; ++i) {
        const Fp2RadarZone *zone = &host->zones[i];
        general[ZONE_ACTIVE + zone->id] = 1;
    }
    general[LEARNED_BACKGROUND_FLAG] = settings->has_background ? UINT8_MAX : 0;
    if (settings->has_background) {
        const Fp2RadarBackgroundCell *cell = settings->background;
        for (size_t i = 0; i < FP2_RADAR_BACKGROUND_CELLS; ++i) {
            uint8_t *dst = general + LEARNED_BACKGROUND + 4 * i;
            dst[0] = (uint8_t)cell[i].strength;
            dst[1] = (uint8_t)(cell[i].strength >> 8);
            dst[2] = cell[i].counts;
            dst[3] = cell[i].reserved;
        }
    }
    if (settings->has_fall_presence_baseline) {
        const Fp2RadarFallPresenceBaseline *baseline = &settings->fall_presence_baseline;
        memcpy(general + FALL_PRESENCE_BINS, baseline->bins, sizeof(baseline->bins));
        general[FALL_PRESENCE_MARKER] = FALL_PRESENCE_PRESENT;
        general[FALL_PRESENCE_LEVEL] = baseline->level;
    }
}

void fp2_mss_encode_settings(Fp2MssSettingsRecords *records, Fp2RadarSettingsSlot slot,
                              const Fp2RadarHostLink *host, const Fp2MssBootSettings *settings,
                              const Fp2RadarFrameConfig *config) {
    const Fp2MssSettingsRecord record = fp2_mss_settings_record(records, slot);
    if (!record.bytes) {
        return;
    }
    const size_t body_size = record.size - FP2_MSS_SETTINGS_CRC_BYTES;
    switch (slot) {
    case FP2_RADAR_SETTINGS_GENERAL:
        encode_general(record.bytes, host, settings, config);
        break;
    case FP2_RADAR_SETTINGS_ZONES:
        // The two reserved slots do not participate in UART geometry changes.
        memset(record.bytes + FP2_RADAR_MASK_BYTES, 0, FP2_RADAR_MAX_ZONES * FP2_RADAR_MASK_BYTES);
        for (size_t i = 0; i < host->zone_count; ++i) {
            const Fp2RadarZone *zone = &host->zones[i];
            memcpy(record.bytes + zone->id * FP2_RADAR_MASK_BYTES, zone->raw, sizeof(zone->raw));
        }
        break;
    case FP2_RADAR_SETTINGS_TIMEOUT:
        memcpy(record.bytes, host->timeout_mask, body_size);
        break;
    case FP2_RADAR_SETTINGS_INTERFERENCE:
        memcpy(record.bytes, host->fallback_mask, body_size);
        break;
    case FP2_RADAR_SETTINGS_ROOM:
        memcpy(record.bytes, host->room_mask, body_size);
        break;
    case FP2_RADAR_SETTINGS_FALL:
        memcpy(record.bytes, host->scene_settings.fall_mask, body_size);
        break;
    case FP2_RADAR_SETTINGS_BOOT_SELECTOR:
        record.bytes[0] = 0xaa;
        record.bytes[FP2_MSS_BOOT_SELECTOR_SCENE] = host->scene_mode;
        record.bytes[4] = host->sleep_enabled;
        record.bytes[15] = 0x55;
        break;
    default:
        return;
    }
    write_record_crc(record);
}

void fp2_mss_schedule_settings(Fp2MssSettingsSchedule *schedule, uint8_t changes) {
    schedule->pending |= changes;
    for (unsigned i = 0; i < FP2_RADAR_SETTINGS_BOOT_SELECTOR; ++i) {
        if ((changes & (1u << i)) != 0) {
            // A save happens when the tick finds the countdown already at zero.
            schedule->remaining[i] = (uint8_t)(31 + i);
        }
    }
}

void fp2_mss_tick_settings(Fp2MssSettingsSchedule *schedule) {
    for (unsigned i = 0; i < FP2_RADAR_SETTINGS_BOOT_SELECTOR; ++i) {
        if (schedule->remaining[i] != 0) {
            --schedule->remaining[i];
        }
    }
}

bool fp2_mss_tick_sleep_calibration(Fp2MssSettingsSchedule *schedule, Fp2RadarHostLink *host) {
    const Fp2RadarSleepCalibrationAction action = fp2_radar_host_sleep_calibration_tick(host);
    if (action == FP2_RADAR_SLEEP_CALIBRATION_SAVE) {
        schedule->pending |= 1u << FP2_RADAR_SETTINGS_GENERAL;
        schedule->remaining[FP2_RADAR_SETTINGS_GENERAL] = 0;
    }
    return action == FP2_RADAR_SLEEP_CALIBRATION_RESTART;
}

Fp2RadarSettingsSlot fp2_mss_take_ready_settings(Fp2MssSettingsSchedule *schedule) {
    for (unsigned i = 0; i < FP2_RADAR_SETTINGS_BOOT_SELECTOR; ++i) {
        if ((schedule->pending & (1u << i)) != 0 && schedule->remaining[i] == 0) {
            schedule->pending &= (uint8_t)~(1u << i);
            return (Fp2RadarSettingsSlot)i;
        }
    }
    return FP2_RADAR_SETTINGS_RECORDS;
}
