#include "release.h"

#include <string.h>

enum {
    SELECTOR = 0x30000,
    FACTORY_NORMAL = 0x40000,
    FACTORY_FALL = 0x100000,
    UPDATE_NORMAL = 0x2d2000,
    SECOND_STAGE = 0x380000,
    UPDATE_FALL = 0x392000,
    FALL_MODEL = 0x440000,
    UPDATE_SLEEP = 0x460000,
    UPDATE_MARKER = 0x510000,
    MSTR_HEADER = 24,
    MSTR_ROW = 32,
    RPRC_HEADER = 24,
    RPRC_SECTION = 24,
    MEMBER_COUNT = 3,
    HEADER_SIZE = MSTR_HEADER + MEMBER_COUNT * MSTR_ROW + 8,
};

static const uint32_t CORE_MSS = UINT32_C(0x35510000);
static const uint32_t CORE_BSS = UINT32_C(0xb5510000);
static const uint32_t CORE_DSS = UINT32_C(0xd5510000);

typedef struct {
    Fp2RadarBootRead read;
    void *context;
} Flash;

typedef struct {
    uint32_t start;
    uint32_t end;
} Slot;

typedef enum {
    NORMAL,
    FALL,
    SLEEP,
} Scene;

static uint32_t word(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static uint64_t signature(const uint8_t *bytes) {
    return (uint64_t)word(bytes) << 32 | word(bytes + 4);
}

static uint64_t crc64(uint64_t crc, const uint8_t *data, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint64_t)data[i] << 56;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc << 1) ^ (crc >> 63 ? UINT64_C(0x1b) : 0);
        }
    }
    return crc;
}

static bool check_member_crc(Flash flash, uint32_t offset, uint32_t size, uint64_t expected) {
    uint8_t page[512];
    uint64_t crc = 0;
    while (size != 0) {
        const size_t count = size > sizeof(page) ? sizeof(page) : size;
        if (!flash.read(flash.context, offset, page, count)) {
            return false;
        }
        crc = crc64(crc, page, count);
        offset += (uint32_t)count;
        size -= (uint32_t)count;
    }
    return crc == expected;
}

static bool within(uint32_t address, uint32_t length, uint32_t start, uint32_t end) {
    return address >= start && address < end && length <= end - address;
}

static bool load_address(uint32_t core, uint32_t address, uint32_t length, uint32_t *target) {
    if (core == CORE_MSS && within(address, length, 0, 0x40000)) {
        *target = address;
        return true;
    }
    if (core == CORE_BSS &&
        (within(address, length, 0, 0x40000) || within(address, length, 0x80000, 0x88000))) {
        *target = UINT32_C(0x40000000) + address;
        return true;
    }
    if (core == CORE_DSS && within(address, length, 0x7e0000, 0x820000)) {
        *target = UINT32_C(0x57000000) + address;
        return true;
    }
    if (core == CORE_DSS && within(address, length, 0x20000000, 0x200c0000)) {
        *target = UINT32_C(0x31000000) + address;
        return true;
    }
    return false;
}

static bool parse_member(Flash flash, uint32_t offset, uint32_t length,
                         uint32_t core, Fp2RadarBootPlan *plan) {
    uint8_t header[RPRC_HEADER];
    if (length < sizeof(header) || !flash.read(flash.context, offset, header, sizeof(header)) ||
        word(header) != UINT32_C(0x43525052)) {
        return false;
    }
    const uint32_t entry = word(header + 4);
    const uint32_t count = word(header + 12);
    if (count == 0 || count > FP2_RADAR_BOOT_SECTIONS - plan->section_count) {
        return false;
    }

    bool vectors = false;
    bool entry_loaded = false;
    uint32_t position = RPRC_HEADER;
    for (uint32_t i = 0; i < count; ++i) {
        uint8_t section[RPRC_SECTION];
        if (length - position < sizeof(section) ||
            !flash.read(flash.context, offset + position, section, sizeof(section))) {
            return false;
        }
        position += RPRC_SECTION;
        const uint32_t address = word(section);
        const uint32_t size = word(section + 8);
        if (word(section + 4) != 0 || size == 0 || size > length - position) {
            return false;
        }
        const uint32_t padded = (size + 7) & ~UINT32_C(7);
        uint32_t destination;
        if (address % 4 != 0 || padded > length - position ||
            !load_address(core, address, padded, &destination)) {
            return false;
        }
        plan->sections[plan->section_count++] = (Fp2RadarBootSection){
            .flash_offset = offset + position,
            .load_address = destination,
            .copy_size = padded,
        };
        vectors |= address == 0 && size >= 60;
        entry_loaded |= within(entry & ~UINT32_C(1), 2, address, address + size);
        position += padded;
    }
    if (position != length || (core == CORE_MSS && (!vectors || !entry_loaded))) {
        return false;
    }
    if (core == CORE_MSS) {
        plan->mss_entry = entry;
    }
    return true;
}

static bool validate_slot(Flash flash, Slot slot, Fp2RadarBootPlan *plan) {
    uint8_t header[HEADER_SIZE];
    const uint32_t size = slot.end - slot.start;
    if (size < sizeof(header) || !flash.read(flash.context, slot.start, header, sizeof(header)) ||
        word(header) != UINT32_C(0x5254534d) || word(header + 4) != MEMBER_COUNT ||
        word(header + 8) != 55 || word(header + HEADER_SIZE - 8) != 6 ||
        word(header + HEADER_SIZE - 4) != UINT32_C(0x444e454d)) {
        return false;
    }
    const uint32_t package_size = word(header + 20);
    const uint64_t expected_crc = signature(header + 12);
    memset(header + 12, 0, 8);
    if (package_size < HEADER_SIZE || package_size > size - 4 ||
        crc64(0, header, sizeof(header)) != expected_crc) {
        return false;
    }

    const uint32_t cores[] = {CORE_MSS, CORE_BSS, CORE_DSS};
    uint32_t previous_end = HEADER_SIZE;
    for (size_t i = 0; i < MEMBER_COUNT; ++i) {
        const uint8_t *row = header + MSTR_HEADER + i * MSTR_ROW;
        const uint32_t offset = word(row + 8);
        const uint32_t length = word(row + 20);
        if (word(row + 4) != cores[i] || offset % 8 != 0 ||
            offset < previous_end || offset > package_size || length > package_size - offset ||
            !check_member_crc(flash, slot.start + offset, length, signature(row + 12)) ||
            !parse_member(flash, slot.start + offset, length, cores[i], plan)) {
            return false;
        }
        previous_end = offset + length;
    }
    plan->package_offset = slot.start;
    return true;
}

static Slot release_slot(Fp2RadarRelease release, Scene scene) {
    static const uint32_t offsets[] = {FP2_RADAR_RELEASE_NORMAL_OFFSET, FP2_RADAR_RELEASE_FALL_OFFSET,
                                      FP2_RADAR_RELEASE_SLEEP_OFFSET, FP2_RADAR_RELEASE_BANK_BYTES};
    return (Slot){release.bank + offsets[scene], release.bank + offsets[scene + 1]};
}

bool fp2_radar_validate_release_bank(Fp2RadarBootRead read, void *context, uint32_t bank) {
    if (bank != FP2_RADAR_RELEASE_BANK_A && bank != FP2_RADAR_RELEASE_BANK_B) {
        return false;
    }
    const Fp2RadarRelease release = {0, bank};
    for (Scene scene = NORMAL; scene <= SLEEP; ++scene) {
        Fp2RadarBootPlan plan = {0};
        if (!validate_slot((Flash){read, context}, release_slot(release, scene), &plan)) {
            return false;
        }
    }
    return true;
}

static bool plan_release(Flash flash, Fp2RadarBootAttempt mark_attempt,
                         Scene scene, Fp2RadarBootPlan *plan) {
    Fp2RadarReleases releases;
    if (!fp2_radar_find_releases(flash.read, flash.context, &releases)) {
        return false;
    }

    const Fp2RadarRelease trial = releases.trial;
    if (mark_attempt && trial.generation && validate_slot(flash, release_slot(trial, scene), plan)) {
        const uint32_t marker = fp2_radar_release_record(trial.generation) + FP2_RADAR_RELEASE_ATTEMPT;
        uint8_t bytes[8];
        if (mark_attempt(flash.context, marker) &&
            flash.read(flash.context, marker, bytes, sizeof(bytes)) &&
            word(bytes) == 0 && word(bytes + 4) == 0) {
            plan->generation = trial.generation;
            return true;
        }
    }
    for (size_t i = 0; i < 2; ++i) {
        *plan = (Fp2RadarBootPlan){0};
        const Fp2RadarRelease confirmed = releases.confirmed[i];
        if (confirmed.generation && validate_slot(flash, release_slot(confirmed, scene), plan)) {
            plan->generation = confirmed.generation;
            return true;
        }
    }
    return false;
}

static bool plan_boot(Flash flash, Fp2RadarBootAttempt mark_attempt, bool use_releases,
                      Fp2RadarBootPlan *plan) {
    Slot primary = {UPDATE_NORMAL, SECOND_STAGE};
    Slot fallback = {FACTORY_NORMAL, FACTORY_FALL};
    uint8_t selector[16];
    bool attempt_update = false;

    *plan = (Fp2RadarBootPlan){0};
    if (flash.read(flash.context, SELECTOR, selector, sizeof(selector)) &&
        selector[0] == 0xaa && selector[15] == 0x55) {
        Scene scene = NORMAL;
        if (selector[4] == 1 || selector[2] == 9) {
            scene = SLEEP;
        } else if (selector[2] == 8) {
            scene = FALL;
        }
        if (use_releases && plan_release(flash, mark_attempt, scene, plan)) {
            return true;
        }
        *plan = (Fp2RadarBootPlan){0};
        attempt_update = true;
        if (selector[5] == 1) {
            static const uint8_t expected[] = "www.aqara.com";
            uint8_t marker[sizeof(expected) - 1];
            attempt_update = flash.read(flash.context, UPDATE_MARKER, marker, sizeof(marker)) &&
                             memcmp(marker, expected, sizeof(marker)) == 0;
        }
        if (attempt_update && scene == SLEEP) {
            primary = (Slot){UPDATE_SLEEP, UPDATE_MARKER};
        } else if (attempt_update && scene == FALL) {
            primary = (Slot){UPDATE_FALL, FALL_MODEL};
            fallback = (Slot){FACTORY_FALL, 0x1a0000};
        }
    }

    if (attempt_update && validate_slot(flash, primary, plan)) {
        return true;
    }
    *plan = (Fp2RadarBootPlan){0};
    if (validate_slot(flash, fallback, plan)) {
        return true;
    }
    *plan = (Fp2RadarBootPlan){0};
    return false;
}

bool fp2_radar_plan_stage_boot(Fp2RadarBootRead read, void *context, Fp2RadarBootPlan *plan) {
    return plan_boot((Flash){read, context}, NULL, false, plan);
}

bool fp2_radar_plan_recoverable_boot(Fp2RadarBootRead read, Fp2RadarBootAttempt mark_attempt,
                                    void *context, Fp2RadarBootPlan *plan) {
    return plan_boot((Flash){read, context}, mark_attempt, true, plan);
}
