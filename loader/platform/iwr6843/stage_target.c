#include "mss_flash.h"
#include "../../core/release.h"
#include "stage_recovery.h"

#define CR4_SOFT_RESET UINT32_C(0xffffff04)
#define TOPRCM_BSSCTL UINT32_C(0xffffe108)
#define TOPRCM_SPARE0 UINT32_C(0xffffe1ec)

static bool read_flash(void *context, uint32_t offset, void *data, size_t size) {
    if (!*(bool *)context) {
        return false;
    }
    fp2_mss_flash_read_mapped(offset, data, size);
    return true;
}

static bool consume_attempt(void *context, uint32_t offset) {
    if (offset < FP2_RADAR_RELEASE_JOURNAL || offset >= FP2_RADAR_RELEASE_BANK_A ||
        (offset - FP2_RADAR_RELEASE_JOURNAL) % FP2_RADAR_RELEASE_RECORD_BYTES !=
            FP2_RADAR_RELEASE_ATTEMPT) {
        return false;
    }
    return fp2_mss_flash_program_erased_zero(offset, context);
}

// The radar subsystem's RAM cannot be written from the MSS while its two
// access keys are set: a write there stalls the bus for good. Drop the keys
// and the subsystem's boot status before the first BSS section and restore
// the keys after the last. The run field in bits 31:24
// is left alone; without the keys back the application never starts.
static void open_radar_subsystem_ram(void) {
    volatile uint32_t *const control = (volatile uint32_t *)(uintptr_t)TOPRCM_BSSCTL;
    volatile uint32_t *const status = (volatile uint32_t *)(uintptr_t)TOPRCM_SPARE0;
    if (*control >> 16) {
        *control &= ~UINT32_C(0x0000ff00);
        *control &= ~UINT32_C(0x00ff0000);
        *control &= ~UINT32_C(0x000000ff);
        *status &= UINT32_C(0x0000ffff);
    }
}

static void close_radar_subsystem_ram(void) {
    volatile uint32_t *const control = (volatile uint32_t *)(uintptr_t)TOPRCM_BSSCTL;
    if (*control >> 16) {
        *control = (*control & ~UINT32_C(0x00ff0000)) | UINT32_C(0x00ad0000);
        *control = (*control & ~UINT32_C(0x0000ff00)) | UINT32_C(0x0000ad00);
    }
}

static bool radar_subsystem_ram(Fp2RadarBootSection section) {
    return section.load_address >> 24 == 0x40;
}

static void copy_section(Fp2RadarBootSection section) {
    uint32_t buffer[128];
    for (uint32_t offset = 0; offset < section.copy_size;) {
        const uint32_t remaining = section.copy_size - offset;
        const uint32_t count = remaining < sizeof(buffer) ? remaining : sizeof(buffer);
        fp2_mss_flash_read_mapped(section.flash_offset + offset, buffer, count);
        for (uint32_t i = 0; i < count; i += sizeof(*buffer)) {
            const uint32_t address = section.load_address + offset + i;
            // Address zero is physical TCMA, including the reset vector.
            __asm__ volatile ("str %0, [%1]" : : "r" (buffer[i / sizeof(*buffer)]),
                              "r" (address) : "memory");
        }
        offset += count;
    }
}

_Noreturn void fp2_radar_stage_main(void) {
    __fp2_boot_receipt[0] = 0;
    fp2_radar_stage_recovery(true);
    Fp2RadarBootPlan plan;
    bool readable = fp2_mss_flash_map_read();
    if (readable && fp2_radar_plan_recoverable_boot(read_flash, consume_attempt, &readable, &plan)) {
        const Fp2RadarBootSection *vectors = NULL;
        bool subsystem_open = false;
        for (size_t i = 0; i < plan.section_count; ++i) {
            const bool subsystem = radar_subsystem_ram(plan.sections[i]);
            if (subsystem && !subsystem_open) {
                open_radar_subsystem_ram();
            } else if (!subsystem && subsystem_open) {
                close_radar_subsystem_ram();
            }
            subsystem_open = subsystem;
            if (plan.sections[i].load_address == 0) {
                vectors = &plan.sections[i];
            } else {
                copy_section(plan.sections[i]);
            }
        }
        if (subsystem_open) {
            close_radar_subsystem_ram();
        }
        // Publish the application vectors after all three cores' sections.
        __fp2_boot_receipt[1] = plan.generation;
        __fp2_boot_receipt[2] = ~plan.generation;
        __fp2_boot_receipt[0] = FP2_RADAR_BOOT_RECEIPT_MAGIC;
        copy_section(*vectors);
        __asm__ volatile ("dsb sy" ::: "memory");
        volatile uint32_t *const reset = (volatile uint32_t *)(uintptr_t)CR4_SOFT_RESET;
        *reset = (*reset & ~UINT32_C(0xff)) | UINT32_C(0xad);
        __asm__ volatile ("dsb sy" ::: "memory");
    }

    for (;;) {
        fp2_radar_stage_recovery(false);
    }
}
