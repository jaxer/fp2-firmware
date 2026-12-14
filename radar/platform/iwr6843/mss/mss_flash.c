#include "mss_flash.h"
#ifdef FP2_RADAR_CAPTURE
#include "mss_clock.h"
#endif

#define QSPI_REGISTERS UINT32_C(0xc0800000)
#define FLASH_WINDOW UINT32_C(0xc0000000)
#define FLASH_PHASE_OFFSET UINT32_C(0x36000)
#define FLASH_FALL_MODEL_OFFSET UINT32_C(0x440000)
#define FALL_MODEL_L3_MSS_ADDRESS UINT32_C(0x51000000)
#define FALL_MODEL_TRANSFER_BYTES UINT32_C(0x20000)
#define QSPI_ENABLE (UINT32_C(1) << 31)

enum {
    SPI_CLOCK_CONTROL = 0x40,
    SPI_DEVICE_CONTROL = 0x44,
    SPI_COMMAND = 0x48,
    SPI_STATUS = 0x4c,
    SPI_DATA = 0x50,
    SPI_SETUP0 = 0x54,
    SPI_SWITCH = 0x64,
    SPI_BUSY = 1,
    SPI_MAPPED = 1,
    SPI_CS0_CONFIG = 0x1f,
    SPI_DIVIDER_10_MHZ = 19,  // The normal MSS peripheral clock is 200 MHz.
    SPI_READ_24BIT = (2u << 8) | 0x03u,
    SPI_IDLE_POLL_LIMIT = 10000,
    SPI_PROGRAM_MAPPED = 0x02u << 16 | 2u << 8,
    SPI_FRAME = 1u << 15,
    SPI_WORD_BITS = 19,
    SPI_SINGLE_READ = 1u << 16,
    SPI_SINGLE_WRITE = 2u << 16,
    NOR_WRITE_ENABLE = 0x06,
    NOR_READ_STATUS = 0x05,
    NOR_SECTOR_ERASE = 0x20,
    NOR_BUSY = 1,
    NOR_WRITE_LATCH = 2,
    NOR_WRITE_TIMEOUT_MS = 500,
    NOR_PROGRAM_POLL_LIMIT = 20000,
    NOR_ERASE_POLL_LIMIT = 400000,
    NOR_PROGRAM_BYTES = 8,
};

enum {
    WAIT_TO_ERASE,
    ERASE_IN_PROGRESS,
    PROGRAM_IN_PROGRESS,
};

static volatile uint32_t *reg(unsigned offset) {
    return (volatile uint32_t *)(uintptr_t)(QSPI_REGISTERS + offset);
}

#ifdef FP2_RADAR_CAPTURE
// Millisecond RTI resolution leaves at least 6 ms for validation, wire time,
// the NOR's 3 ms maximum program time and readback, regardless of tick phase.
enum { CAPTURE_PROGRAM_BUDGET_MS = 7 };
static bool capture_program_active;
static uint32_t capture_program_started;

static bool capture_program_expired(void) {
    return capture_program_active &&
        (uint32_t)(*fp2_radar_rti(RTIFRC0) - capture_program_started) >=
            CAPTURE_PROGRAM_BUDGET_MS;
}
#endif

static bool wait_idle(void) {
    unsigned polls = 0;
#ifdef FP2_RADAR_CAPTURE
    if (capture_program_expired()) {
        return false;
    }
#endif
    while ((*reg(SPI_STATUS) & SPI_BUSY) != 0) {
#ifdef FP2_RADAR_CAPTURE
        if (capture_program_expired()) {
            return false;
        }
#endif
        if (++polls == SPI_IDLE_POLL_LIMIT) {
            return false;
        }
    }

    return true;
}

static void select_port(uint32_t setup) {
    if (setup != 0) {
        *reg(SPI_SETUP0) = setup;
        *reg(SPI_SWITCH) |= SPI_MAPPED;
    } else {
        *reg(SPI_SWITCH) &= ~(uint32_t)SPI_MAPPED;
    }
    __asm__ volatile ("dsb sy" ::: "memory");
}

bool fp2_mss_flash_map_read(void) {
    if (!wait_idle()) {
        return false;
    }
    select_port(0);
    *reg(SPI_DEVICE_CONTROL) &= ~(uint32_t)SPI_CS0_CONFIG;
    *reg(SPI_CLOCK_CONTROL) &= ~QSPI_ENABLE;
    *reg(SPI_CLOCK_CONTROL) = (*reg(SPI_CLOCK_CONTROL) & ~UINT32_C(0xffff)) | SPI_DIVIDER_10_MHZ;
    *reg(SPI_CLOCK_CONTROL) |= QSPI_ENABLE;
    select_port(SPI_READ_24BIT);
    return true;
}

void fp2_mss_flash_read_mapped(uint32_t address, void *output, size_t size) {
    const volatile uint32_t *const flash =
        (const volatile uint32_t *)(uintptr_t)(FLASH_WINDOW + address);
    uint8_t *record = output;
    size_t offset = 0;
    for (size_t word = 0; offset < size; ++word) {
        uint32_t value = flash[word];
        for (unsigned byte = 0; byte < sizeof(value) && offset < size; ++byte) {
            record[offset++] = (uint8_t)value;
            value >>= 8;
        }
    }
}

bool fp2_mss_flash_read_phase(uint8_t record[FP2_RADAR_PHASE_RECORD_SIZE]) {
    if (!fp2_mss_flash_map_read()) {
        return false;
    }
    fp2_mss_flash_read_mapped(FLASH_PHASE_OFFSET, record, FP2_RADAR_PHASE_RECORD_SIZE);
    return true;
}

bool fp2_mss_flash_read_settings(Fp2MssSettingsRecords *records) {
    if (!fp2_mss_flash_map_read()) {
        return false;
    }
    fp2_mss_flash_read_mapped(FP2_MSS_SETTINGS_ADDRESS, records->general, sizeof(records->general));
    fp2_mss_flash_read_mapped(FP2_MSS_ZONE_MASKS_ADDRESS, records->zones, sizeof(records->zones));
    fp2_mss_flash_read_mapped(FP2_MSS_ROOM_MASK_ADDRESS, records->room, sizeof(records->room));
    fp2_mss_flash_read_mapped(FP2_MSS_TIMEOUT_MASK_ADDRESS, records->timeout, sizeof(records->timeout));
    fp2_mss_flash_read_mapped(FP2_MSS_FALLBACK_MASK_ADDRESS, records->fallback, sizeof(records->fallback));
    if (fp2_mss_has_saved_fall_mask(records)) {
        fp2_mss_flash_read_mapped(FP2_MSS_FALL_MASK_ADDRESS, records->fall, sizeof(records->fall));
    }
    return true;
}

bool fp2_mss_flash_read_boot_selector(Fp2MssSettingsRecords *records) {
    if (!fp2_mss_flash_map_read()) {
        return false;
    }
    fp2_mss_flash_read_mapped(FP2_MSS_BOOT_SELECTOR_ADDRESS, records->boot_selector, sizeof(records->boot_selector));
    return true;
}

bool fp2_mss_flash_load_fall_model(void) {
    if (!fp2_mss_flash_map_read()) {
        return false;
    }

    const volatile uint32_t *const flash =
        (const volatile uint32_t *)(uintptr_t)(FLASH_WINDOW + FLASH_FALL_MODEL_OFFSET);
    volatile uint32_t *const shared = (volatile uint32_t *)(uintptr_t)FALL_MODEL_L3_MSS_ADDRESS;
    for (size_t word = 0; word < FALL_MODEL_TRANSFER_BYTES / sizeof(*shared); ++word) {
        shared[word] = flash[word];
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    return true;
}

static bool spi_write(uint32_t value, unsigned width, unsigned frame_words) {
    if (!wait_idle()) {
        return false;
    }
    *reg(SPI_DATA) = value;
    *reg(SPI_COMMAND) = ((width - 1) << SPI_WORD_BITS) | SPI_SINGLE_WRITE | SPI_FRAME |
                       (frame_words - 1);
    return true;
}

static bool read_status(uint8_t *status) {
    if (!spi_write(NOR_READ_STATUS, 8, 2) || !wait_idle()) {
        return false;
    }
    *reg(SPI_COMMAND) = (7u << SPI_WORD_BITS) | SPI_SINGLE_READ | SPI_FRAME;
    if (!wait_idle()) {
        return false;
    }
    *status = (uint8_t)*reg(SPI_DATA);
    return true;
}

static bool write_enable(void) {
    uint8_t status;
    return spi_write(NOR_WRITE_ENABLE, 8, 1) && read_status(&status) &&
           (status & (NOR_BUSY | NOR_WRITE_LATCH)) == NOR_WRITE_LATCH;
}

static void program_mapped(uint32_t offset, uint64_t value) {
    const uintptr_t address = FLASH_WINDOW + offset;
    select_port(SPI_PROGRAM_MAPPED);
    // The mapped controller sends one program command for the two-word burst.
    __asm__ volatile ("stmia %0, {%Q1, %R1}\n\tdsb sy" : : "r" (address), "r" (value) : "memory");
}

static bool wait_nor_readable(unsigned limit, bool issued, bool *readable) {
    if (!wait_idle()) {
        return false;
    }
    select_port(0);
    for (unsigned i = 0; i < limit; ++i) {
        uint8_t status;
        if (!read_status(&status)) {
            return false;
        }
        if ((status & NOR_BUSY) == 0) {
            select_port(SPI_READ_24BIT);
            *readable = true;
            return issued;
        }
    }
    return false;
}

#ifdef FP2_RADAR_CAPTURE
static bool page_bytes_match(uint32_t address, const uint8_t *bytes, size_t count) {
    while (count != 0) {
        if (capture_program_expired()) {
            return false;
        }
        uint32_t word = *(const volatile uint32_t *)(uintptr_t)
            (FLASH_WINDOW + (address & ~UINT32_C(3)));
        if ((address & 3u) == 0 && count >= sizeof(word)) {
            uint32_t expected = UINT32_MAX;
            if (bytes) {
                expected = (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
                           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
                bytes += sizeof(word);
            }
            if (word != expected) {
                return false;
            }
            address += sizeof(word);
            count -= sizeof(word);
            continue;
        }
        unsigned available = sizeof(word) - (address & 3u);
        if (available > count) {
            available = (unsigned)count;
        }
        word >>= (address & 3u) * 8u;
        address += available;
        count -= available;
        for (unsigned i = 0; i < available; ++i) {
            const uint8_t expected = bytes ? *bytes++ : UINT8_MAX;
            if ((uint8_t)word != expected) {
                return false;
            }
            word >>= 8;
        }
    }
    return true;
}

static bool program_erased_page(uint32_t address, const uint8_t *bytes, size_t count,
                                 bool *readable) {
    enum { PAGE_BYTES = 256, FLASH_BYTES = 0x800000 };
    if (!readable || !*readable || !bytes || count == 0 || count > PAGE_BYTES ||
        address > FLASH_BYTES - count || (address & (PAGE_BYTES - 1)) + count > PAGE_BYTES) {
        return false;
    }
    if (!page_bytes_match(address, NULL, count)) {
        return false;
    }
    *readable = false;
    select_port(0);
    if (!write_enable()) {
        return false;
    }
    if (count == NOR_PROGRAM_BYTES && address % NOR_PROGRAM_BYTES == 0) {
        uint64_t value;
        memcpy(&value, bytes, sizeof(value));
        program_mapped(address, value);
        if (!wait_idle()) {
            return false;
        }
        select_port(0);
    } else {
        // TI's QSPIFlash_singleWrite uses this command/address/byte sequence.
        // One 256-byte W25Q64JV program takes at most 3 ms, plus 208 us at 10 MHz.
        if (!spi_write(0x02, 8, (unsigned)count + 2) ||
            !spi_write(address, 24, (unsigned)count + 1)) {
            return false;
        }
        for (size_t i = 0; i < count; ++i) {
            if (!spi_write(bytes[i], 8, 1)) {
                return false;
            }
        }
    }
    while (!capture_program_expired()) {
        uint8_t status;
        if (!read_status(&status)) {
            return false;
        }
        if ((status & NOR_BUSY) == 0) {
            select_port(SPI_READ_24BIT);
            *readable = true;
            return page_bytes_match(address, bytes, count);
        }
    }
    return false;
}

bool fp2_mss_flash_program_erased_page(uint32_t address, const uint8_t *bytes, size_t count,
                                      bool *readable) {
    capture_program_started = *fp2_radar_rti(RTIFRC0);
    capture_program_active = true;
    const bool result = program_erased_page(address, bytes, count, readable);
    if (!result && readable && capture_program_expired()) {
        *readable = false;
    }
    capture_program_active = false;
    return result;
}
#endif

bool fp2_mss_flash_program_erased_word(uint32_t address, const uint8_t bytes[8], bool *readable) {
    uint64_t erased;
    if (!*readable || address % NOR_PROGRAM_BYTES != 0) {
        return false;
    }
    fp2_mss_flash_read_mapped(address, &erased, sizeof(erased));
    if (erased != UINT64_MAX) {
        return false;
    }
    *readable = false;
    select_port(0);
    const bool issued = write_enable();
    if (issued) {
        uint64_t value;
        memcpy(&value, bytes, sizeof(value));
        program_mapped(address, value);
    }
    return wait_nor_readable(NOR_PROGRAM_POLL_LIMIT, issued, readable);
}

bool fp2_mss_flash_program_erased_zero(uint32_t address, bool *readable) {
    static const uint8_t zero[8] = {0};
    return fp2_mss_flash_program_erased_word(address, zero, readable);
}

bool fp2_mss_flash_erase_sector(uint32_t address, bool *readable) {
    if (!*readable || address % 4096 != 0) {
        return false;
    }
    *readable = false;
    select_port(0);
    const bool issued = write_enable() && spi_write(NOR_SECTOR_ERASE, 8, 2) &&
                        spi_write(address, 24, 1);
    return wait_nor_readable(NOR_ERASE_POLL_LIMIT, issued, readable);
}

static bool permitted_record(Fp2MssSettingsRecord record) {
    size_t body_size;
    switch (record.address) {
    case FP2_MSS_BOOT_SELECTOR_ADDRESS:
        body_size = FP2_MSS_BOOT_SELECTOR_BYTES;
        break;
    case FP2_MSS_SETTINGS_ADDRESS:
        body_size = FP2_MSS_SETTINGS_BYTES;
        break;
    case FP2_MSS_ZONE_MASKS_ADDRESS:
        body_size = FP2_MSS_ZONE_MASKS_BYTES;
        break;
    case FP2_MSS_ROOM_MASK_ADDRESS:
    case FP2_MSS_TIMEOUT_MASK_ADDRESS:
    case FP2_MSS_FALLBACK_MASK_ADDRESS:
    case FP2_MSS_FALL_MASK_ADDRESS:
        body_size = FP2_RADAR_MASK_BYTES;
        break;
    default:
        return false;
    }
    return record.bytes && record.size == body_size + FP2_MSS_SETTINGS_CRC_BYTES;
}

bool fp2_mss_flash_start_write(Fp2MssFlashWrite *write, Fp2MssSettingsRecord record,
                               uint32_t now_ms) {
    if (write->record.bytes || !permitted_record(record) || !fp2_mss_flash_map_read()) {
        return false;
    }
    *write = (Fp2MssFlashWrite){.record = record, .started_ms = now_ms, .step = WAIT_TO_ERASE};
    return true;
}

static Fp2MssFlashWriteResult finish_write(Fp2MssFlashWrite *write, Fp2MssFlashWriteResult result) {
    write->record.bytes = NULL;
    if (wait_idle()) {
        select_port(SPI_READ_24BIT);
    }
    return result;
}

Fp2MssFlashWriteResult fp2_mss_flash_poll_write(Fp2MssFlashWrite *write, uint32_t now_ms) {
    if (!write->record.bytes) {
        return FP2_MSS_FLASH_FAILED;
    }
    if (!wait_idle()) {
        return finish_write(write, FP2_MSS_FLASH_FAILED);
    }
    select_port(0);
    uint8_t status;
    if (!read_status(&status)) {
        return finish_write(write, FP2_MSS_FLASH_FAILED);
    }
    if ((status & NOR_BUSY) != 0) {
        if (now_ms - write->started_ms >= NOR_WRITE_TIMEOUT_MS) {
            return finish_write(write, FP2_MSS_FLASH_FAILED);
        }
        return FP2_MSS_FLASH_BUSY;
    }
    if (write->step == WAIT_TO_ERASE) {
        if (!write_enable() || !spi_write(NOR_SECTOR_ERASE, 8, 2) ||
            !spi_write(write->record.address, 24, 1)) {
            return finish_write(write, FP2_MSS_FLASH_FAILED);
        }
        write->step = ERASE_IN_PROGRESS;
        write->started_ms = now_ms;
        return FP2_MSS_FLASH_BUSY;
    }

    size_t count = write->record.size - write->written;
    if (count > NOR_PROGRAM_BYTES) {
        count = NOR_PROGRAM_BYTES;
    }
    if (write->step == PROGRAM_IN_PROGRESS) {
        uint8_t actual[NOR_PROGRAM_BYTES];
        select_port(SPI_READ_24BIT);
        fp2_mss_flash_read_mapped(write->record.address + write->written, actual, count);
        if (memcmp(actual, write->record.bytes + write->written, count) != 0) {
            return finish_write(write, FP2_MSS_FLASH_FAILED);
        }
        write->written += count;
        if (write->written == write->record.size) {
            return finish_write(write, FP2_MSS_FLASH_WRITTEN);
        }
        count = write->record.size - write->written;
        if (count > NOR_PROGRAM_BYTES) {
            count = NOR_PROGRAM_BYTES;
        }
        select_port(0);
    }
    if (!write_enable()) {
        return finish_write(write, FP2_MSS_FLASH_FAILED);
    }
    uint64_t value = UINT64_MAX;
    memcpy(&value, write->record.bytes + write->written, count);
    program_mapped(write->record.address + write->written, value);
    write->step = PROGRAM_IN_PROGRESS;
    write->started_ms = now_ms;
    return FP2_MSS_FLASH_BUSY;
}
