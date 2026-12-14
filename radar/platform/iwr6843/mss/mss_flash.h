#ifndef FP2_RADAR_MSS_FLASH_H
#define FP2_RADAR_MSS_FLASH_H

#include "radar_antenna.h"
#include "mss_settings.h"

// Select 24-bit single-lane reads. The boot ROM must have set up the QSPI
// pins and clocks. Mapped reads require an aligned offset and an idle NOR.
bool fp2_mss_flash_map_read(void);
void fp2_mss_flash_read_mapped(uint32_t address, void *output, size_t size);

// Program one eight-byte aligned, erased word with zero. No erase is issued.
// The caller must own the QSPI controller and verify the word by readback.
// The readable flag records whether the NOR can safely be read on return.
bool fp2_mss_flash_program_erased_zero(uint32_t address, bool *readable);
bool fp2_mss_flash_program_erased_word(uint32_t address, const uint8_t bytes[8], bool *readable);
#ifdef FP2_RADAR_CAPTURE
// One pre-erased page fragment, without wrapping a 256-byte page. A failed
// timeout leaves readable false; the caller must stop using the NOR. Controller
// and NOR polling share one 7 ms RTI deadline, including validation and readback.
bool fp2_mss_flash_program_erased_page(uint32_t address, const uint8_t *bytes, size_t count,
                                      bool *readable);
#endif
bool fp2_mss_flash_erase_sector(uint32_t address, bool *readable);

// Read the unit's phase record through the QSPI memory window. Call after
// the MSS clock and boot-ROM flash pins are available and with QSPI idle.
bool fp2_mss_flash_read_phase(uint8_t record[FP2_RADAR_PHASE_RECORD_SIZE]);
bool fp2_mss_flash_read_settings(Fp2MssSettingsRecords *records);
bool fp2_mss_flash_read_boot_selector(Fp2MssSettingsRecords *records);

// Load the mode 8 coefficients and initial score history into shared L3.
// Call after DSS readiness, when any startup copy from this L3 range is complete.
bool fp2_mss_flash_load_fall_model(void);

typedef enum {
    FP2_MSS_FLASH_FAILED,
    FP2_MSS_FLASH_BUSY,
    FP2_MSS_FLASH_WRITTEN,
} Fp2MssFlashWriteResult;

typedef struct {
    Fp2MssSettingsRecord record;
    size_t written;
    uint32_t started_ms;
    unsigned step;
} Fp2MssFlashWrite;

// Keep the record buffer stable until the write finishes. The QSPI controller
// is reserved for this operation while polling returns BUSY.
bool fp2_mss_flash_start_write(Fp2MssFlashWrite *write, Fp2MssSettingsRecord record,
                               uint32_t now_ms);
Fp2MssFlashWriteResult fp2_mss_flash_poll_write(Fp2MssFlashWrite *write, uint32_t now_ms);

#endif
