#ifndef FP2_RADAR_RELEASE_INSTALL_H
#define FP2_RADAR_RELEASE_INSTALL_H

#include "release.h"

enum {
    FP2_RADAR_INSTALL_SECTOR = 4096,
    FP2_RADAR_INSTALL_BLOCK = 512,
    FP2_RADAR_INSTALL_WORD = 8,
};

typedef struct {
    Fp2RadarBootRead read;
    bool (*erase)(void *context, uint32_t sector);
    bool (*program)(void *context, uint32_t offset, const uint8_t bytes[FP2_RADAR_INSTALL_WORD]);
    void *context;
} Fp2RadarInstallPort;

typedef struct {
    Fp2RadarRelease release;
    uint32_t next;
    uint32_t crc32;
    bool armed;
    bool failed;
} Fp2RadarInstall;

// Check the running release and allocate the other bank. BEGIN is read-only.
bool fp2_radar_install_begin(Fp2RadarInstall *install, Fp2RadarInstallPort port,
                            uint32_t running, uint32_t generation, uint32_t crc32);
// Loader recovery preserves a bootable confirmed bank without relying on a
// running application. An unattempted trial is retired before bank erasure.
bool fp2_radar_install_begin_recovery(Fp2RadarInstall *install, Fp2RadarInstallPort port,
                                     uint32_t generation, uint32_t crc32);
bool fp2_radar_install_write(Fp2RadarInstall *install, Fp2RadarInstallPort port,
                            uint32_t offset, const uint8_t block[FP2_RADAR_INSTALL_BLOCK]);
// Verify the complete bank and publish its header, then arm the journal last.
bool fp2_radar_install_seal(Fp2RadarInstall *install, Fp2RadarInstallPort port);

#endif
