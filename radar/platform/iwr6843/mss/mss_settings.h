#ifndef FP2_RADAR_MSS_SETTINGS_H
#define FP2_RADAR_MSS_SETTINGS_H

#include "host_link.h"
#include "mss_fall_presence.h"

enum {
    FP2_MSS_BOOT_SELECTOR_ADDRESS = 0x30000,
    FP2_MSS_BOOT_SELECTOR_BYTES = 60,
    FP2_MSS_BOOT_SELECTOR_SCENE = 2,
    FP2_MSS_SETTINGS_ADDRESS = 0x31000,
    FP2_MSS_SETTINGS_BYTES = 3000,
    FP2_MSS_ZONE_MASKS_ADDRESS = 0x32000,
    FP2_MSS_ZONE_MASKS_BYTES = 32 * FP2_RADAR_MASK_BYTES,
    FP2_MSS_ROOM_MASK_ADDRESS = 0x33000,
    FP2_MSS_TIMEOUT_MASK_ADDRESS = 0x34000,
    FP2_MSS_FALLBACK_MASK_ADDRESS = 0x35000,
    FP2_MSS_FALL_MASK_ADDRESS = 0x37000,
    FP2_MSS_SETTINGS_CRC_BYTES = 2,
};

typedef struct {
    uint8_t general[FP2_MSS_SETTINGS_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
    uint8_t zones[FP2_MSS_ZONE_MASKS_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
    uint8_t room[FP2_RADAR_MASK_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
    uint8_t timeout[FP2_RADAR_MASK_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
    uint8_t fallback[FP2_RADAR_MASK_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
    uint8_t fall[FP2_RADAR_MASK_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
    uint8_t boot_selector[FP2_MSS_BOOT_SELECTOR_BYTES + FP2_MSS_SETTINGS_CRC_BYTES];
} Fp2MssSettingsRecords;

typedef struct {
    Fp2RadarBackgroundCell background[FP2_RADAR_BACKGROUND_CELLS];
    Fp2RadarFallPresenceBaseline fall_presence_baseline;
    bool has_general;
    bool has_background;
    bool has_fall_presence_baseline;
} Fp2MssBootSettings;

// Restore into a freshly initialized link and normal-mode frame configuration.
// The configuration borrows the masks and zones from host.
void fp2_mss_restore_settings(Fp2MssBootSettings *settings, Fp2RadarHostLink *host,
                              Fp2RadarFrameConfig *config, const Fp2MssSettingsRecords *records);
bool fp2_mss_has_saved_fall_mask(const Fp2MssSettingsRecords *records);
// Recovery from a bad general-record CRC at boot. Retain opaque bytes, write
// the factory default fields/maps and compute record CRCs. The record also
// holds serialized runtime pointer words; they stay opaque and boot rebuilds
// them before use.
bool fp2_mss_default_normal_records(Fp2MssSettingsRecords *records);

typedef struct {
    uint8_t *bytes;
    size_t size;
    uint32_t address;
} Fp2MssSettingsRecord;

typedef struct {
    uint8_t pending;
    uint8_t remaining[FP2_RADAR_SETTINGS_RECORDS];
} Fp2MssSettingsSchedule;

Fp2MssSettingsRecord fp2_mss_settings_record(Fp2MssSettingsRecords *records, Fp2RadarSettingsSlot slot);
void fp2_mss_encode_update_selector(Fp2MssSettingsRecords *records, bool requested);
// Encode the live fields into the corresponding flash record. Existing
// general settings not owned by the normal application keep their bytes.
void fp2_mss_encode_settings(Fp2MssSettingsRecords *records, Fp2RadarSettingsSlot slot,
                              const Fp2RadarHostLink *host, const Fp2MssBootSettings *settings,
                              const Fp2RadarFrameConfig *config);
void fp2_mss_schedule_settings(Fp2MssSettingsSchedule *schedule, uint8_t changes);
void fp2_mss_tick_settings(Fp2MssSettingsSchedule *schedule);
// Advance the mode 9 bed calibration counter. Returns true when a warm reset is due.
bool fp2_mss_tick_sleep_calibration(Fp2MssSettingsSchedule *schedule, Fp2RadarHostLink *host);
Fp2RadarSettingsSlot fp2_mss_take_ready_settings(Fp2MssSettingsSchedule *schedule);

#endif
