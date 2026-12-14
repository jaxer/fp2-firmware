#include "radar_capture_store.h"

#include <string.h>

enum { FIND_SLOT, CHECK_ERASED, WRITE_PAYLOAD, WRITE_HEADER, COMMIT, DONE, FAILED, FULL, WRITE_ATTACHMENT, WAIT_GAP };

uint32_t fp2_capture_crc32(uint32_t crc, const void *bytes, size_t count) {
    const uint8_t *input = bytes;
    for (size_t i = 0; i < count; ++i) {
        crc ^= input[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1) ? UINT32_C(0xedb88320) : 0);
        }
    }
    return crc;
}

static uint32_t header_crc(Fp2RadarCaptureHeader header) {
    header.header_crc32 = 0;
    return ~fp2_capture_crc32(UINT32_MAX, &header, sizeof(header));
}

static bool supported(const Fp2RadarCaptureHeader *h) {
    return h->magic == FP2_CAPTURE_MAGIC && h->version == FP2_CAPTURE_VERSION &&
           h->header_bytes == sizeof(*h) && h->record_bytes == FP2_CAPTURE_RECORD_BYTES &&
           h->cube_bytes == FP2_CAPTURE_CUBE_BYTES && h->history_bytes == FP2_CAPTURE_HISTORY_BYTES &&
           h->conditioned_bytes == FP2_CAPTURE_CONDITIONED_BYTES && h->points_bytes == FP2_CAPTURE_POINTS_BYTES &&
           h->ranges == 212 && h->loops == 72 && h->antennas == 12 && h->history_frames == 8 &&
           h->oldest < 8 && h->mode <= 4 && h->dynamic_count <= 130 &&
           h->static_count <= 130 - h->dynamic_count && h->waveform == 1 && (h->flags & ~UINT32_C(63)) == 0 &&
           h->reason <= FP2_CAPTURE_MSS_EVENT;
}

bool fp2_capture_store_attach(Fp2CaptureStore *s, uint32_t bytes,
    bool (*read)(void *context, uint32_t offset, void *output, size_t count), void *context) {
    if (!read || bytes%8 || bytes>0x20000 || bytes<512) return false;
    s->read_attachment=read; s->attachment_context=context;
    s->attachment_bytes=bytes; s->attachment_crc=UINT32_MAX;
    s->header.flags|=16;
    return true;
}

bool fp2_capture_store_begin(Fp2CaptureStore *s, Fp2CaptureStorePort port,
                             const Fp2CaptureExtent *extents, size_t extent_count,
                             const Fp2RadarCaptureRequest *request, uint32_t now_ms) {
    *s = (Fp2CaptureStore){.extents = extents, .extent_count = extent_count, .request = *request,
                           .crc = UINT32_MAX, .step = FAILED, .slot_bytes = FP2_CAPTURE_SLOT_BYTES};
    for (size_t i = 0; i < extent_count; ++i) {
        const uint32_t start = extents[i].start, end = extents[i].end;
        if (start % FP2_CAPTURE_SECTOR || end % FP2_CAPTURE_SECTOR || start >= end || end > 0x800000) {
            return false;
        }
        for (size_t j = 0; j < i; ++j) {
            if (start < extents[j].end && extents[j].start < end) {
                return false;
            }
        }
    }
    if (!extent_count || request->magic != FP2_CAPTURE_MAGIC || request->snapshot_address % 4 ||
        request->snapshot_address < 0x7e0000 || request->snapshot_address > 0x820000 - FP2_CAPTURE_SNAPSHOT_BYTES ||
        request->cube_address % 4 || request->cube_address < 0x20000000 ||
        request->cube_address > 0x200c0000 - FP2_CAPTURE_CUBE_BYTES ||
        !port.read_dss(port.context, request->snapshot_address, &s->header, sizeof(s->header)) ||
        !supported(&s->header) || s->header.frame_number != request->frame_number) {
        return false;
    }
    s->address = extents[0].start;
    s->end = extents[0].end;
    s->header.clock_ms = now_ms;
    s->step = FIND_SLOT;
    return true;
}

bool fp2_capture_store_compact(Fp2CaptureStore *s, Fp2CaptureStorePort port,
    const Fp2CaptureExtent *extents, size_t count, uint32_t frame, uint32_t events,
    uint32_t now_ms, uint32_t bytes,
    bool (*read)(void *context, uint32_t offset, void *output, size_t length)) {
    (void)port;
    *s=(Fp2CaptureStore){.extents=extents,.extent_count=count,.step=FAILED,
        .slot_bytes=FP2_CAPTURE_COMPACT_SLOT};
    if (!count || bytes+512>FP2_CAPTURE_COMPACT_SLOT || !fp2_capture_store_attach(s,bytes,read,NULL)) return false;
    for (size_t i=0;i<count;++i) {
        if (extents[i].start%4096 || extents[i].end%4096 || extents[i].start>=extents[i].end ||
            extents[i].end>0x800000) return false;
        for (size_t j=0;j<i;++j)
            if (extents[i].start<extents[j].end && extents[j].start<extents[i].end) return false;
    }
    s->header=(Fp2RadarCaptureHeader){.magic=FP2_CAPTURE_COMPACT_MAGIC,.version=1,
        .header_bytes=512,.record_bytes=512+bytes,.frame_number=frame,.reason=FP2_CAPTURE_MSS_EVENT,
        .clock_ms=now_ms,.flags=16};
    memcpy(s->header.reserved,&frame,4);memcpy(s->header.reserved+4,&events,4);
    s->address=extents[0].start;s->end=extents[0].end;s->step=FIND_SLOT;
    return true;
}

bool fp2_capture_store_has_next(const Fp2CaptureStore *s) {
    if (s->address <= s->end && s->end - s->address >= 2u * s->slot_bytes) {
        return true;
    }
    for (size_t i = s->extent + 1; i < s->extent_count; ++i) {
        if (s->extents[i].end - s->extents[i].start >= s->slot_bytes) {
            return true;
        }
    }
    return false;
}

static bool erased(const uint8_t *bytes, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        if (bytes[i] != 255) {
            return false;
        }
    }
    return true;
}

static bool write_word(Fp2CaptureStorePort port, uint32_t address, const uint8_t bytes[8]) {
    uint8_t check[8];
    return port.program(port.context, address, bytes) &&
           port.read_flash(port.context, address, check, sizeof(check)) &&
           memcmp(check, bytes, sizeof(check)) == 0;
}

static bool write_bytes(Fp2CaptureStorePort port, uint32_t address, const uint8_t *bytes,
    size_t count, bool (*page)(void *,uint32_t,const uint8_t *,size_t)) {
    if (!page) return count==8 && write_word(port,address,bytes);
    uint8_t check[256];
    return page(port.context,address,bytes,count) &&
        port.read_flash(port.context,address,check,count) && !memcmp(check,bytes,count);
}

static void finish_payload(Fp2CaptureStore *s) {
    s->offset=8;
    if (s->header.flags&FP2_CAPTURE_BLOCKING_RAW) s->step=WAIT_GAP;
    else {s->header.header_crc32=header_crc(s->header);s->step=WRITE_HEADER;}
}

static unsigned poll_store(Fp2CaptureStore *s, Fp2CaptureStorePort port,
    bool (*page)(void *,uint32_t,const uint8_t *,size_t)) {
    uint8_t bytes[256];
    if (s->step == FIND_SLOT) {
        if (s->address > s->end || s->slot_bytes > s->end - s->address) {
            if (++s->extent == s->extent_count) {
                s->step = FULL;
            } else {
                s->address = s->extents[s->extent].start;
                s->end = s->extents[s->extent].end;
            }
        } else {
            Fp2RadarCaptureHeader previous;
            if (!port.read_flash(port.context, s->address, &previous, sizeof(previous))) {
                s->step = FAILED;
            } else if (erased((const uint8_t *)&previous, sizeof(previous))) {
                unsigned index=0;
                for (size_t i=0;i<s->extent;++i)
                    index+=(s->extents[i].end-s->extents[i].start)/s->slot_bytes;
                index+=(s->address-s->extents[s->extent].start)/s->slot_bytes;
                if (s->attachment_bytes && s->header.magic!=FP2_CAPTURE_COMPACT_MAGIC && index>=4) {
                    s->step=FAILED;
                    return FP2_CAPTURE_STORE_FAILED;
                }
                s->header.index=index;
                s->attachment_address=s->header.magic==FP2_CAPTURE_COMPACT_MAGIC ? s->address+512 : 0x770000+index*0x20000;
                s->offset = 0;
                s->step = CHECK_ERASED;
            } else if ((supported(&previous) || previous.magic==FP2_CAPTURE_COMPACT_MAGIC) &&
                       header_crc(previous) == previous.header_crc32) {
                s->address += s->slot_bytes;
            } else {
                s->step = FAILED;  // Preserve a partial or foreign record.
            }
        }
    } else if (s->step == CHECK_ERASED) {
        if (!port.read_flash(port.context, s->address + s->offset, bytes, sizeof(bytes)) ||
            !erased(bytes, sizeof(bytes))) {
            s->step = FAILED;
        } else if ((s->offset += sizeof(bytes)) == s->slot_bytes) {
            s->offset = 0;
            s->step = s->header.magic==FP2_CAPTURE_COMPACT_MAGIC ? WRITE_ATTACHMENT : WRITE_PAYLOAD;
        }
    } else if (s->step == WRITE_PAYLOAD) {
        const uint32_t source = s->offset < FP2_CAPTURE_CUBE_BYTES ? s->request.cube_address + s->offset :
            s->request.snapshot_address + sizeof(s->header) + s->offset - FP2_CAPTURE_CUBE_BYTES;
        const uint32_t address=s->address+sizeof(s->header)+s->offset;
        size_t count=page?256-(address&255):8;
        if (count>FP2_CAPTURE_PAYLOAD_BYTES-s->offset) count=FP2_CAPTURE_PAYLOAD_BYTES-s->offset;
        // Cube/snapshot spans must never be crossed by a single source read.
        if (s->offset<FP2_CAPTURE_CUBE_BYTES && count>FP2_CAPTURE_CUBE_BYTES-s->offset)
            count=FP2_CAPTURE_CUBE_BYTES-s->offset;
        if (!port.read_dss(port.context, source, bytes, count) ||
            !write_bytes(port,address,bytes,count,page)) {
            s->step = FAILED;
        } else {
            s->crc = fp2_capture_crc32(s->crc, bytes, count);
            if ((s->offset += (uint32_t)count) == FP2_CAPTURE_PAYLOAD_BYTES) {
                s->header.payload_crc32 = ~s->crc;
                if (s->attachment_bytes) { s->offset=0; s->step=WRITE_ATTACHMENT; }
                else {
                    finish_payload(s);
                }
            }
        }
    } else if (s->step == WRITE_ATTACHMENT) {
        const uint32_t address=s->attachment_address+s->offset;
        size_t count=page?256-(address&255):8;
        if(count>s->attachment_bytes-s->offset)count=s->attachment_bytes-s->offset;
        if (!s->read_attachment(s->attachment_context,s->offset,bytes,count) ||
            !write_bytes(port,address,bytes,count,page)) s->step=FAILED;
        else {
            s->attachment_crc=fp2_capture_crc32(s->attachment_crc,bytes,count);
            if ((s->offset+=(uint32_t)count)==s->attachment_bytes) {
                const uint32_t fields[]={s->attachment_address,s->attachment_bytes,~s->attachment_crc};
                memcpy(s->header.reserved+8,fields,sizeof(fields));
                if (s->header.magic==FP2_CAPTURE_COMPACT_MAGIC) s->header.payload_crc32=~s->attachment_crc;
                finish_payload(s);
            }
        }
    } else if (s->step == WRITE_HEADER) {
        const uint32_t address=s->address+s->offset;
        size_t count=page?256-(address&255):8;
        if(count>sizeof(s->header)-s->offset)count=sizeof(s->header)-s->offset;
        if (!write_bytes(port,address,(const uint8_t *)&s->header+s->offset,count,page)) {
            s->step = FAILED;
        } else if ((s->offset += (uint32_t)count) == sizeof(s->header)) {
            s->step = COMMIT;
        }
    } else if (s->step == COMMIT) {
        s->step = write_word(port, s->address, (const uint8_t *)&s->header) ? DONE : FAILED;
    }
    return s->step == WAIT_GAP ? FP2_CAPTURE_STORE_RELEASE : s->step == DONE ? FP2_CAPTURE_STORE_DONE : s->step == FAILED ? FP2_CAPTURE_STORE_FAILED :
           s->step == FULL ? FP2_CAPTURE_STORE_FULL : FP2_CAPTURE_STORE_BUSY;
}

unsigned fp2_capture_store_poll(Fp2CaptureStore *s,Fp2CaptureStorePort port) {
    return poll_store(s,port,NULL);
}
unsigned fp2_capture_store_poll_page(Fp2CaptureStore *s,Fp2CaptureStorePort port,
    bool (*page)(void *,uint32_t,const uint8_t *,size_t)) {
    return poll_store(s,port,page);
}
bool fp2_capture_store_finish_gap(Fp2CaptureStore *s,uint32_t gap_ms,uint32_t serviced_gap_ms) {
    if(s->step!=WAIT_GAP)return false;
    memcpy(s->header.reserved+44,&serviced_gap_ms,4);
    memcpy(s->header.reserved+52,&gap_ms,4);
    s->header.header_crc32=header_crc(s->header);s->step=WRITE_HEADER;
    return true;
}
