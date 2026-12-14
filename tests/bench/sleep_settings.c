// Host wrapper around the MSS host link and settings store, for ctypes tests.
#include <string.h>
#include "mss_settings.h"

static Fp2RadarHostLink link;
static Fp2RadarFrameConfig frame;
static Fp2MssBootSettings boot;
static Fp2MssSettingsRecords records;
static Fp2MssSettingsSchedule schedule;

void init(const uint8_t *general, Fp2RadarHostWrite write) {
    records = (Fp2MssSettingsRecords){0};
    frame = (Fp2RadarFrameConfig){0};
    schedule = (Fp2MssSettingsSchedule){0};
    memcpy(records.general, general, sizeof(records.general));
    fp2_radar_host_init(&link, 9, write, NULL);
    fp2_mss_restore_settings(&boot, &link, &frame, &records);
    link.scene_mode = FP2_RADAR_SCENE_SLEEP;
}

void startup(void) {
    fp2_radar_host_heartbeat(&link);
    fp2_radar_host_working_mode(&link);
}

void receive(const uint8_t *data, size_t size) {
    fp2_radar_host_feed(&link, data, size);
}

void snapshot(uint32_t *state) {
    state[0] = link.sensitivity;
    memcpy(&state[1], &link.angle_degrees, sizeof(state[1]));
    state[2] = link.orientation_mount;
    state[3] = link.orientation_scene;
    state[4] = link.sleep_enabled;
    state[5] = link.scene_settings.sleep_bed_marker;
    state[6] = link.scene_settings.sleep_bed_threshold;
    state[7] = link.scene_settings.sleep_zone_mount;
    state[8] = link.scene_settings.sleep_zone_size;
    state[9] = link.scene_settings.bed_height;
    state[10] = link.compensate_angle;
    state[11] = link.configuring_bed;
    state[12] = link.bed_calibration_passes;
    state[13] = fp2_radar_host_sleep_bed_threshold(&link);
    state[14] = link.targets_enabled;
    state[15] = link.next_sequence;
    state[16] = link.settings_changes != 0;
}

void calibrated(uint16_t threshold) {
    fp2_radar_host_sleep_calibration_complete(&link, threshold);
}

const uint8_t *save(void) {
    fp2_mss_encode_settings(&records, FP2_RADAR_SETTINGS_GENERAL, &link, &boot, &frame);
    return records.general;
}

uint8_t tick(void) {
    const bool reset = fp2_mss_tick_sleep_calibration(&schedule, &link);
    const bool save = fp2_mss_take_ready_settings(&schedule) == FP2_RADAR_SETTINGS_GENERAL;
    return (uint8_t)(2 * reset + save);
}
