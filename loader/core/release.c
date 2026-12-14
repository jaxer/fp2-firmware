#include "release.h"

enum {
    BANK_ID_OFFSET = 0,
    BANK_ID_INVERSE_OFFSET = 4,
    BANK_HEADER_BYTES = 16,
    FOOTER_MAGIC_OFFSET = 12,
};

static uint32_t read_word(const uint8_t bytes[4]) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static bool marker_is(const uint8_t *marker, uint32_t value) {
    return read_word(marker) == value && read_word(marker + 4) == value;
}

uint32_t fp2_radar_release_record(uint32_t generation) {
    return FP2_RADAR_RELEASE_JOURNAL + (generation - 1) * FP2_RADAR_RELEASE_RECORD_BYTES;
}

static uint32_t header_generation(const uint8_t header[BANK_HEADER_BYTES]) {
    const uint32_t generation = read_word(header + 4);
    if (read_word(header) == FP2_RADAR_RELEASE_MAGIC && read_word(header + 8) == ~generation &&
        read_word(header + FOOTER_MAGIC_OFFSET) == FP2_RADAR_RELEASE_MAGIC &&
        generation <= FP2_RADAR_RELEASE_MAX) {
        return generation;
    }
    return 0;
}

static const uint32_t banks[] = {FP2_RADAR_RELEASE_BANK_A, FP2_RADAR_RELEASE_BANK_B};

static bool record_belongs_to(const uint8_t *record, uint32_t id) {
    return read_word(record + BANK_ID_OFFSET) == id &&
           read_word(record + BANK_ID_INVERSE_OFFSET) == ~id &&
           marker_is(record + FP2_RADAR_RELEASE_ARM, 0);
}

bool fp2_radar_find_releases(Fp2RadarBootRead read, void *context, Fp2RadarReleases *releases) {
    *releases = (Fp2RadarReleases){0};
    uint32_t generations[2];
    for (size_t i = 0; i < 2; ++i) {
        uint8_t header[BANK_HEADER_BYTES];
        if (!read(context, banks[i], header, sizeof(header))) {
            return false;
        }
        generations[i] = header_generation(header);
    }
    if ((generations[0] | generations[1]) == 0) {
        return true;
    }

    // Only the two matching bank headers can authorize a boot. A record
    // remains in the journal even when its bank is being erased for reuse.
    for (uint32_t id = 0; id < 2; ++id) {
        const uint32_t generation = generations[id];
        if (generation == 0) {
            continue;
        }
        uint8_t record[FP2_RADAR_RELEASE_RECORD_BYTES];
        if (!read(context, fp2_radar_release_record(generation), record, sizeof(record))) {
            *releases = (Fp2RadarReleases){0};
            return false;
        }
        if (!record_belongs_to(record, id)) {
            continue;
        }
        const Fp2RadarRelease release = {generation, banks[id]};
        if (marker_is(record + FP2_RADAR_RELEASE_ATTEMPT, 0) &&
            marker_is(record + FP2_RADAR_RELEASE_CONFIRM, 0)) {
            releases->confirmed[id] = release;
        } else if (marker_is(record + FP2_RADAR_RELEASE_ATTEMPT, UINT32_MAX) &&
                   marker_is(record + FP2_RADAR_RELEASE_CONFIRM, UINT32_MAX) &&
                   generation > releases->trial.generation) {
            releases->trial = release;
        }
    }

    if (releases->confirmed[1].generation > releases->confirmed[0].generation) {
        const Fp2RadarRelease older = releases->confirmed[0];
        releases->confirmed[0] = releases->confirmed[1];
        releases->confirmed[1] = older;
    }
    if (releases->trial.generation <= releases->confirmed[0].generation ||
        releases->trial.generation < generations[0] ||
        releases->trial.generation < generations[1]) {
        releases->trial = (Fp2RadarRelease){0};
    }
    return true;
}

bool fp2_radar_confirm_release(Fp2RadarBootRead read, Fp2RadarBootAttempt program,
                              void *context, uint32_t generation) {
    if (generation == 0 || generation > FP2_RADAR_RELEASE_MAX) {
        return false;
    }
    const uint32_t address = fp2_radar_release_record(generation);
    uint8_t record[FP2_RADAR_RELEASE_RECORD_BYTES], header[BANK_HEADER_BYTES];
    if (!read(context, address, record, sizeof(record))) {
        return false;
    }
    const uint32_t id = read_word(record + BANK_ID_OFFSET);
    if (id >= 2 || !record_belongs_to(record, id) ||
        !marker_is(record + FP2_RADAR_RELEASE_ATTEMPT, 0) ||
        !read(context, banks[id], header, sizeof(header)) || header_generation(header) != generation) {
        return false;
    }
    uint8_t *const marker = record + FP2_RADAR_RELEASE_CONFIRM;
    if (marker_is(marker, 0)) {
        return true;
    }
    const uint32_t offset = address + FP2_RADAR_RELEASE_CONFIRM;
    return marker_is(marker, UINT32_MAX) && program(context, offset) &&
           read(context, offset, marker, 8) && marker_is(marker, 0);
}
