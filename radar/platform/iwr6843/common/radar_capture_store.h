#ifndef FP2_RADAR_CAPTURE_STORE_H
#define FP2_RADAR_CAPTURE_STORE_H

#include "radar_capture.h"

typedef struct {
    bool (*read_flash)(void *context, uint32_t address, void *bytes, size_t count);
    bool (*read_dss)(void *context, uint32_t address, void *bytes, size_t count);
    bool (*program)(void *context, uint32_t address, const uint8_t bytes[8]);
    void *context;
} Fp2CaptureStorePort;

typedef struct {
    uint32_t start, end;
} Fp2CaptureExtent;

// Allocation order is deliberate. The factory fall, model and sleep regions
// (including the tail gap) are unused by this normal-only bench image.
#define FP2_CAPTURE_EXTENTS { \
    {0x6a0000, 0x7f0000}, \
    {0x392000, 0x510000}, \
    {0x100000, 0x2c0000}, \
    {0x511000, 0x540000}, \
    {0x7f0000, 0x800000} \
}

// New sessions reserve three raw cubes (idle, first birth, first presence),
// plus thirteen 128-KiB exact MSS flight windows. The old four-raw layout stays
// readable by the extractor. These regions are disjoint, including sidecars.
#define FP2_CAPTURE_RAW_EXTENTS { {0x6a0000,0x769000}, {0x392000,0x45b000}, {0x100000,0x1c9000} }
#define FP2_CAPTURE_COMPACT_EXTENTS { {0x1c9000,0x2b0000}, {0x45b000,0x4fb000}, {0x7d0000,0x7f0000} }
#define FP2_CAPTURE_COMPACT_MAGIC UINT32_C(0x31504d43)
#define FP2_CAPTURE_COMPACT_SLOT UINT32_C(0x20000)

typedef struct {
    Fp2RadarCaptureHeader header;
    Fp2RadarCaptureRequest request;
    const Fp2CaptureExtent *extents;
    size_t extent_count, extent;
    uint32_t end, address, offset, crc, slot_bytes;
    unsigned step;
    bool (*read_attachment)(void *context, uint32_t offset, void *bytes, size_t count);
    void *attachment_context;
    uint32_t attachment_bytes, attachment_address, attachment_crc;
} Fp2CaptureStore;

enum { FP2_CAPTURE_STORE_BUSY, FP2_CAPTURE_STORE_DONE, FP2_CAPTURE_STORE_FULL, FP2_CAPTURE_STORE_FAILED, FP2_CAPTURE_STORE_RELEASE };

// Append only to erased, sector-aligned space selected by the bench adapter.
// Never erase. A complete header is committed last; a torn payload is not a
// recording. The DSS must retain both request regions until polling finishes.
bool fp2_capture_store_begin(Fp2CaptureStore *store, Fp2CaptureStorePort port,
                             const Fp2CaptureExtent *extents, size_t extent_count,
                             const Fp2RadarCaptureRequest *request, uint32_t now_ms);
bool fp2_capture_store_has_next(const Fp2CaptureStore *store);
bool fp2_capture_store_attach(Fp2CaptureStore *store, uint32_t bytes,
    bool (*read)(void *context, uint32_t offset, void *output, size_t count), void *context);
bool fp2_capture_store_compact(Fp2CaptureStore *store, Fp2CaptureStorePort port,
    const Fp2CaptureExtent *extents, size_t count, uint32_t frame, uint32_t events,
    uint32_t now_ms, uint32_t bytes,
    bool (*read)(void *context, uint32_t offset, void *output, size_t length));
unsigned fp2_capture_store_poll(Fp2CaptureStore *store, Fp2CaptureStorePort port);

// A page operation never crosses a 256-byte boundary. Ports without a page
// driver use fp2_capture_store_poll and its eight-byte writer.
unsigned fp2_capture_store_poll_page(Fp2CaptureStore *store, Fp2CaptureStorePort port,
    bool (*program_page)(void *context, uint32_t address, const uint8_t *bytes, size_t count));
// Blocking raw mode releases source RAM after payload/sidecar, then commits the
// header only after the next frame supplies its observed acquisition gap.
bool fp2_capture_store_finish_gap(Fp2CaptureStore *store, uint32_t gap_ms, uint32_t serviced_gap_ms);

uint32_t fp2_capture_crc32(uint32_t crc, const void *bytes, size_t count);

#endif
