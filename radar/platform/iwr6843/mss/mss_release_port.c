#include "mss_release_port.h"
#include "mss_flash.h"

_Static_assert((int)FP2_RADAR_INSTALL_BLOCK == (int)FP2_INSTALL_DATA_BYTES, "upload block size");

static bool read_flash(void *context, uint32_t address, void *data, size_t size) {
    if (!*(bool *)context) {
        return false;
    }
    fp2_mss_flash_read_mapped(address, data, size);
    return true;
}

static bool erase_sector(void *context, uint32_t address) {
    return fp2_mss_flash_erase_sector(address, context);
}

static bool program_word(void *context, uint32_t address, const uint8_t bytes[8]) {
    return fp2_mss_flash_program_erased_word(address, bytes, context);
}

bool fp2_mss_install_request(Fp2RadarInstall *install, uint32_t running, bool recovery,
                             Fp2InstallMessage *message, const uint8_t *block) {
    const uint32_t value = message->value;
    bool readable = fp2_mss_flash_map_read();
    const Fp2RadarInstallPort port = {read_flash, erase_sector, program_word, &readable};
    bool accepted = false;
    if (message->command == FP2_INSTALL_BEGIN) {
        accepted = recovery ? fp2_radar_install_begin_recovery(install, port, message->generation, value) :
                   fp2_radar_install_begin(install, port, running, message->generation, value);
    } else if (install->release.generation == message->generation) {
        switch (message->command) {
        case FP2_INSTALL_BLOCK:
            accepted = fp2_radar_install_write(install, port, value, block);
            break;
        case FP2_INSTALL_SEAL:
            accepted = value == 0 && fp2_radar_install_seal(install, port);
            break;
        case FP2_INSTALL_ABORT:
            if (!install->armed && value == 0) {
                *install = (Fp2RadarInstall){0};
                accepted = true;
            }
            break;
        }
    }
    message->value = install->next;
    return accepted;
}
