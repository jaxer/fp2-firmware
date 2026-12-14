#include "release_install.h"

#include <string.h>

enum { MANIFEST_BYTES = 16 };

static bool erased(const uint8_t *bytes, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        if (bytes[i] != UINT8_MAX) {
            return false;
        }
    }
    return true;
}

static void write_word(uint8_t *bytes, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) {
        bytes[i] = (uint8_t)(value >> (i * 8));
    }
}

static void manifest(uint8_t bytes[MANIFEST_BYTES], uint32_t generation) {
    write_word(bytes, FP2_RADAR_RELEASE_MAGIC);
    write_word(bytes + 4, generation);
    write_word(bytes + 8, ~generation);
    write_word(bytes + 12, FP2_RADAR_RELEASE_MAGIC);
}

static bool next_record(Fp2RadarInstallPort port, uint32_t generation) {
    // A torn append consumes its record. Reusing an older record could
    // bind an old trial marker to a different image.
    for (uint32_t i = FP2_RADAR_RELEASE_MAX; i >= generation; --i) {
        uint8_t record[FP2_RADAR_RELEASE_RECORD_BYTES];
        if (!port.read(port.context, fp2_radar_release_record(i), record, sizeof(record)) ||
            !erased(record, sizeof(record))) {
            return false;
        }
    }
    if (generation == 1) {
        return true;
    }
    uint8_t previous[FP2_RADAR_RELEASE_RECORD_BYTES];
    return port.read(port.context, fp2_radar_release_record(generation - 1), previous, sizeof(previous)) &&
           !erased(previous, sizeof(previous));
}

static bool write_verified(Fp2RadarInstallPort port, uint32_t address, const uint8_t word[8]) {
    uint8_t actual[8];
    return port.program(port.context, address, word) &&
           port.read(port.context, address, actual, sizeof(actual)) &&
           memcmp(actual, word, sizeof(actual)) == 0;
}

static bool prepare_install(Fp2RadarInstall *install, Fp2RadarInstallPort port, bool recovery,
                             uint32_t running, uint32_t generation, uint32_t crc32) {
    if (install->release.generation && !install->failed) {
        return install->release.generation == generation && install->crc32 == crc32;
    }
    if (generation == 0 || generation > FP2_RADAR_RELEASE_MAX || generation <= running) {
        return false;
    }
    Fp2RadarReleases releases;
    if (!fp2_radar_find_releases(port.read, port.context, &releases) ||
        (!recovery && releases.trial.generation) ||
        !next_record(port, generation)) {
        return false;
    }
    uint32_t active = 0;
    if (recovery) {
        active = releases.confirmed[0].bank;
        if (releases.confirmed[1].generation &&
            !fp2_radar_validate_release_bank(port.read, port.context, active) &&
            fp2_radar_validate_release_bank(port.read, port.context, releases.confirmed[1].bank)) {
            active = releases.confirmed[1].bank;
        }
        if (releases.trial.generation) {
            static const uint8_t retired[8] = {1};
            const uint32_t marker = fp2_radar_release_record(releases.trial.generation) +
                                    FP2_RADAR_RELEASE_ATTEMPT;
            if (!write_verified(port, marker, retired)) {
                return false;
            }
        }
    } else {
        for (size_t i = 0; i < 2; ++i) {
            if (running && releases.confirmed[i].generation == running) {
                active = releases.confirmed[i].bank;
            }
        }
        if ((running && !active) || (!running && releases.confirmed[0].generation)) {
            return false;
        }
    }
    const uint32_t bank = active == FP2_RADAR_RELEASE_BANK_A ?
                          FP2_RADAR_RELEASE_BANK_B : FP2_RADAR_RELEASE_BANK_A;
    *install = (Fp2RadarInstall){.release = {generation, bank}, .crc32 = crc32};
    return true;
}

bool fp2_radar_install_begin(Fp2RadarInstall *install, Fp2RadarInstallPort port,
                            uint32_t running, uint32_t generation, uint32_t crc32) {
    return prepare_install(install, port, false, running, generation, crc32);
}

bool fp2_radar_install_begin_recovery(Fp2RadarInstall *install, Fp2RadarInstallPort port,
                                     uint32_t generation, uint32_t crc32) {
    return prepare_install(install, port, true, 0, generation, crc32);
}

static bool read_block(Fp2RadarInstallPort port, Fp2RadarRelease release, uint32_t offset,
                       uint8_t block[FP2_RADAR_INSTALL_BLOCK]) {
    if (!port.read(port.context, release.bank + offset, block, FP2_RADAR_INSTALL_BLOCK)) {
        return false;
    }
    if (offset == 0) {
        if (!erased(block, MANIFEST_BYTES)) {
            return false;
        }
        manifest(block, release.generation);
    }
    return true;
}

bool fp2_radar_install_write(Fp2RadarInstall *install, Fp2RadarInstallPort port,
                            uint32_t offset, const uint8_t block[FP2_RADAR_INSTALL_BLOCK]) {
    const Fp2RadarRelease release = install->release;
    if (!release.generation || install->failed || install->armed || offset > install->next ||
        offset > FP2_RADAR_RELEASE_BANK_BYTES - FP2_RADAR_INSTALL_BLOCK ||
        offset % FP2_RADAR_INSTALL_BLOCK != 0) {
        return false;
    }
    uint8_t actual[FP2_RADAR_INSTALL_BLOCK];
    if (offset < install->next) {
        return read_block(port, release, offset, actual) && memcmp(actual, block, sizeof(actual)) == 0;
    }
    const size_t start = offset == 0 ? MANIFEST_BYTES : 0;
    if (start) {
        uint8_t header[MANIFEST_BYTES];
        manifest(header, release.generation);
        if (memcmp(block, header, sizeof(header)) != 0) {
            return false;
        }
    }
    const uint32_t address = release.bank + offset;
    if (offset % FP2_RADAR_INSTALL_SECTOR == 0 && !port.erase(port.context, address)) {
        install->failed = true;
        return false;
    }
    // Before changing any payload words, verify the old header is erased.
    if (start && (!port.read(port.context, address, actual, MANIFEST_BYTES) ||
                  !erased(actual, MANIFEST_BYTES))) {
        install->failed = true;
        return false;
    }
    for (size_t i = start; i < FP2_RADAR_INSTALL_BLOCK; i += FP2_RADAR_INSTALL_WORD) {
        if (!erased(block + i, FP2_RADAR_INSTALL_WORD) &&
            !port.program(port.context, address + (uint32_t)i, block + i)) {
            install->failed = true;
            return false;
        }
    }
    if (!read_block(port, release, offset, actual) || memcmp(actual, block, sizeof(actual)) != 0) {
        install->failed = true;
        return false;
    }
    install->next += FP2_RADAR_INSTALL_BLOCK;
    return true;
}

static bool check_bank(Fp2RadarInstallPort port, Fp2RadarRelease release, uint32_t expected) {
    uint8_t block[FP2_RADAR_INSTALL_BLOCK];
    uint32_t crc = UINT32_MAX;
    for (uint32_t offset = 0; offset < FP2_RADAR_RELEASE_BANK_BYTES; offset += sizeof(block)) {
        if (!read_block(port, release, offset, block)) {
            return false;
        }
        for (size_t i = 0; i < sizeof(block); ++i) {
            crc ^= block[i];
            for (unsigned bit = 0; bit < 8; ++bit) {
                crc = (crc >> 1) ^ ((crc & 1) ? UINT32_C(0xedb88320) : 0);
            }
        }
    }
    return ~crc == expected && fp2_radar_validate_release_bank(port.read, port.context, release.bank);
}

bool fp2_radar_install_seal(Fp2RadarInstall *install, Fp2RadarInstallPort port) {
    if (install->armed) {
        return true;
    }
    const Fp2RadarRelease release = install->release;
    if (!release.generation || install->failed || install->next != FP2_RADAR_RELEASE_BANK_BYTES) {
        return false;
    }
    install->failed = true;
    if (!check_bank(port, release, install->crc32)) {
        return false;
    }

    const uint32_t record = fp2_radar_release_record(release.generation);
    uint8_t journal[FP2_RADAR_RELEASE_RECORD_BYTES];
    if (!port.read(port.context, record, journal, sizeof(journal)) || !erased(journal, sizeof(journal))) {
        return false;
    }
    uint8_t header[MANIFEST_BYTES];
    manifest(header, release.generation);
    const uint32_t bank_id = release.bank == FP2_RADAR_RELEASE_BANK_B ? 1 : 0;
    uint8_t identity[8];
    write_word(identity, bank_id);
    write_word(identity + 4, ~bank_id);
    static const uint8_t arm[8] = {0};
    if (!write_verified(port, release.bank, header) ||
        !write_verified(port, release.bank + 8, header + 8) ||
        !write_verified(port, record, identity) ||
        !write_verified(port, record + FP2_RADAR_RELEASE_ARM, arm)) {
        return false;
    }
    install->armed = true;
    install->failed = false;
    return true;
}
