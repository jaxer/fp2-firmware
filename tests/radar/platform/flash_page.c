#include "mss_flash.h"
#include "radar_capture_store.h"
#include <string.h>

uint8_t flash_page_bytes[256];
bool flash_page_readable;
volatile uint32_t flash_slice_crc;

bool flash_page_test(uint32_t address, size_t count, bool readable, bool store_slice) {
    flash_page_readable = readable;
    const bool ok=fp2_mss_flash_program_erased_page(address, flash_page_bytes, count,
                                           &flash_page_readable);
    if(ok && store_slice) {
        uint8_t check[256];
        fp2_mss_flash_read_mapped(address,check,count);
        if(memcmp(check,flash_page_bytes,count))return false;
        flash_slice_crc=fp2_capture_crc32(UINT32_MAX,check,count);
    }
    return ok;
}
