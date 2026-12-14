#include "mailbox_port.h"
#include "mss_capture.h"
#include "mss_flash.h"
#include "radar_capture_store.h"
#include "release.h"
#include <string.h>

#ifndef FP2_RADAR_CAPTURE_REPORT_BASE
#define FP2_RADAR_CAPTURE_REPORT_BASE 0xf200
#endif
_Static_assert((FP2_RADAR_CAPTURE_REPORT_BASE & 0xff00) == 0xf200 &&
               FP2_RADAR_CAPTURE_REPORT_BASE <= 0xf2d0, "ESP32 bench decoder requires f2xx attributes");

static const Fp2CaptureExtent extents[] = FP2_CAPTURE_EXTENTS;
static const Fp2CaptureExtent raw_extents[] = FP2_CAPTURE_RAW_EXTENTS;
static const Fp2CaptureExtent compact_extents[] = FP2_CAPTURE_COMPACT_EXTENTS;

static bool in_extent(uint32_t address, size_t count) {
    for (size_t i = 0; i < sizeof(extents) / sizeof(*extents); ++i) {
        if (address >= extents[i].start && address <= extents[i].end && count <= extents[i].end - address) {
            return true;
        }
    }
    return false;
}

enum { CAP_IDLE, CAP_PENDING, CAP_ACK };
enum { CAP_PROGRAMS_PER_FRAME=8, CAP_FRAME_DEADLINE_MS=92,
       CAP_PROGRAM_GUARD_MS=9, CAP_STAGE_GUARD_MS=19 };
#ifdef __arm__
__attribute__((section(".capture_stage"),aligned(8)))
#endif
static uint8_t staged[2][FP2_FLIGHT_SIDECAR];
static struct {
    Fp2CaptureStore store;
    Fp2RadarCaptureRequest request;
    Fp2RadarCaptureAck ack;
    uint32_t written, reported;
    uint32_t generation;
    uint8_t phase_record[98];
    unsigned phase;
    struct {uint32_t bytes,frame,events,clock;uint8_t cls;bool valid;} queued;
    uint32_t staged_bytes, raw_observed_ms, frame_received_ms, deadline_ms;
    uint32_t max_delivery_gap, max_serviced_gap, previous_observed_ms;
    unsigned programs, stage;
    bool writing, background, wait_gap, measuring, issued, timing_valid;
    bool frame_received, permission, staged_now;
    bool readable, announced, phase_read;
    uint32_t counters[8], event_frame, event_bits, last_frame, last_raw;
    uint32_t counter_address, counter_word, counter_report_ms, decision_wait_ms;
    uint32_t counter_record[16];
    uint32_t reset_cause, checkpoint_stage, checkpoint_ms;
    uint32_t prior_boot, prior_stage, prior_ms, prior_frame;
    uint32_t reported_histogram_minute;
    bool reset_cause_valid, prior_valid, counter_diagnostic, histogram_reported;
    uint32_t processed, raw_seen, raw_count, last_raw_ms, compact_taken, last_compact_ms, spaced;
    uint16_t histogram[6], completed_histogram[6];
    uint32_t minute, completed_minute, birth_ms, baseline_ms, observed_ms, last_point_ms;
    uint32_t last_class_ms[4];
    uint8_t class_count[4], selected_class;
    bool minute_valid, histogram_valid, pending_birth, present;
    bool compact;
    bool counter_loaded, counter_dirty, counter_full, confirmed, failed;
} capture;

enum { COUNTER_START=0x511000, COUNTER_END=0x540000, COUNTER_MAGIC=0x31545645 };

static void counters_load(void) {
    if (capture.counter_loaded) return;
    if (!fp2_mss_flash_map_read()) return;
    uint32_t record[16], saved[8]={0};
    capture.counter_address=COUNTER_START;
    while (capture.counter_address<COUNTER_END) {
        fp2_mss_flash_read_mapped(capture.counter_address,record,sizeof(record));
        bool empty=true;
        for (unsigned i=0;i<16;++i) empty=empty && record[i]==UINT32_MAX;
        if (empty) break;
        const uint32_t saved_crc=record[11];record[11]=0;
        if (record[0]==COUNTER_MAGIC && record[2]==capture.counter_address &&
            ((record[1]==1 && saved_crc==~fp2_capture_crc32(UINT32_MAX,record,44)) ||
             ((record[1]==2 || record[1]==3) && saved_crc==~fp2_capture_crc32(UINT32_MAX,record,64)))) {
            memcpy(saved,record+3,sizeof(saved));
            if (record[1]==3) {
                capture.prior_boot=record[3];
                capture.prior_stage=record[13];capture.prior_ms=record[14];capture.prior_frame=record[15];
                capture.prior_valid=true;
            }
        }
        // A torn counter entry is consumed, never overwritten. The previous
        // committed totals survive; a torn final entry may lose its increments.
        capture.counter_address+=64;
    }
    for (unsigned i=0;i<8;++i) capture.counters[i]+=saved[i];
    for (unsigned i=0;i<sizeof(raw_extents)/sizeof(*raw_extents);++i) {
        Fp2RadarCaptureHeader h;
        fp2_mss_flash_read_mapped(raw_extents[i].start,&h,sizeof(h));
        const uint32_t crc=h.header_crc32;h.header_crc32=0;
        if (h.magic==FP2_CAPTURE_MAGIC && crc==~fp2_capture_crc32(UINT32_MAX,&h,sizeof(h))) {
            ++capture.raw_count;
            uint32_t events;memcpy(&events,h.reserved+4,4);
            if (h.reason==FP2_CAPTURE_IDLE) capture.raw_seen|=1;
            if (events&FP2_CAPTURE_EVENT_BIRTH) capture.raw_seen|=2;
            if (events&FP2_CAPTURE_EVENT_PRESENCE) capture.raw_seen|=4;
        }
    }
    for (unsigned e=0;e<sizeof(compact_extents)/sizeof(*compact_extents);++e)
        for (uint32_t at=compact_extents[e].start;at+FP2_CAPTURE_COMPACT_SLOT<=compact_extents[e].end;at+=FP2_CAPTURE_COMPACT_SLOT) {
            Fp2RadarCaptureHeader h;fp2_mss_flash_read_mapped(at,&h,sizeof(h));
            const uint32_t crc=h.header_crc32;h.header_crc32=0;
            if(h.magic!=FP2_CAPTURE_COMPACT_MAGIC || crc!=~fp2_capture_crc32(UINT32_MAX,&h,sizeof(h)))continue;
            uint32_t bits;memcpy(&bits,h.reserved+4,4);
            unsigned cls=(bits&FP2_CAPTURE_EVENT_PRESENCE)?0:(bits&FP2_CAPTURE_EVENT_FALL)?1:
                         (bits&FP2_CAPTURE_EVENT_BASELINE)?2:3;
            if(capture.class_count[cls]<255)++capture.class_count[cls];
        }
    capture.counter_loaded=true;
    ++capture.counters[0];capture.counter_dirty=true;
}

static bool flash_available(uint32_t now_ms);

static void counters_poll(void) {
    if (!capture.counter_loaded || capture.phase!=CAP_IDLE ||
        (!capture.counter_dirty && !capture.counter_word) || capture.writing) return;
    if (capture.counter_address>=COUNTER_END) { capture.counter_full=true; return; }
    if (!capture.counter_word) {
        memset(capture.counter_record,0,sizeof(capture.counter_record));
        capture.counter_record[0]=COUNTER_MAGIC;capture.counter_record[1]=2;
        capture.counter_record[2]=capture.counter_address;
        memcpy(capture.counter_record+3,capture.counters,sizeof(capture.counters));
        capture.counter_record[12]=capture.histogram_valid?capture.completed_minute:UINT32_MAX;
        memcpy(capture.counter_record+13,capture.completed_histogram,sizeof(capture.completed_histogram));
        capture.counter_record[11]=~fp2_capture_crc32(UINT32_MAX,capture.counter_record,64);
        capture.counter_word=8;capture.counter_dirty=false;
    }
    const unsigned offset=capture.counter_word==64?0:capture.counter_word;
    capture.issued=true;++capture.programs;
    bool readable=fp2_mss_flash_map_read();
    uint8_t check[8];
    if (!readable || !fp2_mss_flash_program_erased_page(capture.counter_address+offset,
            (const uint8_t *)capture.counter_record+offset,8,&readable)) {
        capture.readable=readable;capture.counter_full=true;return;
    }
    fp2_mss_flash_read_mapped(capture.counter_address+offset,check,8);
    if (memcmp(check,(const uint8_t *)capture.counter_record+offset,8)) { capture.counter_full=true;return; }
    if (capture.counter_word==64) {
        capture.counter_address+=64;
        if (!capture.counter_diagnostic) {
            // Pair each v2 histogram/totals snapshot with a v3 checkpoint. The
            // copied totals are observations, never increments on extraction.
            capture.counter_record[1]=3;
            capture.counter_record[2]=capture.counter_address;
            capture.counter_record[11]=0;
            capture.counter_record[12]=capture.reset_cause;
            capture.counter_record[13]=capture.checkpoint_stage;
            capture.counter_record[14]=capture.checkpoint_ms;
            capture.counter_record[15]=capture.last_frame;
            capture.counter_record[11]=~fp2_capture_crc32(UINT32_MAX,capture.counter_record,64);
            capture.counter_diagnostic=true;capture.counter_word=8;
        } else {
            capture.counter_diagnostic=false;capture.counter_word=0;
        }
    } else capture.counter_word+=8;
}

void fp2_mss_capture_boot(uint32_t reset_cause) {
    capture.reset_cause=reset_cause;
    capture.reset_cause_valid=true;
    capture.checkpoint_stage=FP2_CAPTURE_CHECKPOINT_BOOT;
    capture.checkpoint_ms=0;
}

// Counts actual processed inputs, not invented frames during flash/boot gaps.
void fp2_mss_capture_observe(unsigned points, uint32_t clock_ms) {
    const uint32_t minute=clock_ms/60000;
    if(capture.minute_valid && minute!=capture.minute) {
        memcpy(capture.completed_histogram,capture.histogram,sizeof(capture.histogram));
        capture.completed_minute=capture.minute;capture.histogram_valid=true;
        memset(capture.histogram,0,sizeof(capture.histogram));capture.counter_dirty=true;
    }
    capture.minute=minute;capture.minute_valid=true;
    if(capture.frame_received) {
        const uint32_t gap=clock_ms-capture.previous_observed_ms;
        if(capture.previous_observed_ms && gap>capture.max_delivery_gap)capture.max_delivery_gap=gap;
    }
    capture.previous_observed_ms=clock_ms;capture.observed_ms=clock_ms;
    capture.checkpoint_stage=FP2_CAPTURE_CHECKPOINT_FRAME_COMPLETE;capture.checkpoint_ms=clock_ms;
    if(points)capture.last_point_ms=clock_ms;
    const unsigned bin=points==0?0:points<4?1:points<8?2:points<16?3:points<32?4:5;
    if(capture.histogram[bin]!=UINT16_MAX)++capture.histogram[bin];
}

void fp2_mss_capture_events(uint32_t frame, uint32_t events) {
    capture.last_frame=frame;
    ++capture.processed;
    if(events&FP2_CAPTURE_EVENT_BIRTH) {++capture.counters[1];capture.counter_dirty=true;}
    if((events&FP2_CAPTURE_EVENT_BIRTH) && !capture.pending_birth) {capture.pending_birth=true;capture.birth_ms=capture.observed_ms;}
    if(events&FP2_CAPTURE_EVENT_FALL)capture.present=false;
    if(events&FP2_CAPTURE_EVENT_PRESENCE) {
        capture.present=true;
        if(capture.pending_birth)events|=FP2_CAPTURE_EVENT_BIRTH;
        capture.pending_birth=false;
    } else events&=~FP2_CAPTURE_EVENT_BIRTH;
    if(capture.pending_birth && capture.observed_ms-capture.birth_ms>=2000) {
        events|=FP2_CAPTURE_EVENT_UNCONFIRMED;capture.pending_birth=false;
    }
    if(capture.observed_ms-capture.baseline_ms>=7200000u && !capture.pending_birth &&
       (capture.present || capture.observed_ms-capture.last_point_ms>=2000)) {
        events|=FP2_CAPTURE_EVENT_BASELINE;capture.baseline_ms=capture.observed_ms;
    }
    capture.event_bits=events;
    if (!events) return;
    capture.event_frame=frame;

    if (events&FP2_CAPTURE_EVENT_PRESENCE) ++capture.counters[2];
    if (events&FP2_CAPTURE_EVENT_ZONE) ++capture.counters[3];
    capture.counter_dirty=true;
}

static bool read_flash(void *context, uint32_t address, void *bytes, size_t count) {
    (void)context;
    if (!capture.readable || !in_extent(address, count)) {
        return false;
    }
    fp2_mss_flash_read_mapped(address, bytes, count);
    return true;
}

static bool read_dss(void *context, uint32_t address, void *bytes, size_t count) {
    (void)context;
    uint32_t alias;
    if (address >= 0x7e0000 && address <= 0x820000 && count <= 0x820000 - address) {
        alias = UINT32_C(0x57000000) + address;
    } else if (address >= 0x20000000 && address <= 0x200c0000 && count <= 0x200c0000 - address) {
        alias = UINT32_C(0x51000000) + address - UINT32_C(0x20000000);
    } else {
        return false;
    }
#ifndef FP2_CAPTURE_DSS_ALIAS
#define FP2_CAPTURE_DSS_ALIAS(address) ((const volatile uint8_t *)(uintptr_t)(address))
#endif
    const volatile uint8_t *from = FP2_CAPTURE_DSS_ALIAS(alias);
    uint8_t *to = bytes;
    for (size_t i = 0; i < count; ++i) {
        to[i] = from[i];
    }
    return true;
}

static bool program_page(void *context,uint32_t address,const uint8_t *bytes,size_t count) {
    (void)context;
    capture.issued=true;++capture.programs;
    if (!in_extent(address,count) ||
        !fp2_mss_flash_program_erased_page(address,bytes,count,&capture.readable))return false;
    capture.written+=(uint32_t)count;return true;
}
static bool program(void *context,uint32_t address,const uint8_t bytes[8]) {
    return program_page(context,address,bytes,8);
}
static bool read_staged(void *context,uint32_t offset,void *output,size_t count) {
    (void)context;
    if(offset>capture.staged_bytes || count>capture.staged_bytes-offset)return false;
    memcpy(output,staged[capture.stage]+offset,count);return true;
}
static const Fp2CaptureStorePort port = {read_flash, read_dss, program, NULL};

void fp2_mss_capture_begin_frame(uint32_t clock_ms) {
    capture.frame_received_ms=clock_ms;capture.frame_received=true;
    capture.programs=0;capture.timing_valid=false;
}
void fp2_mss_capture_measurement(void) {capture.measuring=true;}

static bool flash_available(uint32_t now_ms) {
    if(capture.issued || !capture.readable)return false;
    if(!capture.measuring)return true; // Pre-RF boot words, never erase here.
#if FP2_RADAR_CAPTURE_RAW
    if(capture.writing && !capture.background && !capture.wait_gap)return true;
#endif
    if(capture.programs>=CAP_PROGRAMS_PER_FRAME)return false;
    // Reserve 9 ms for the 7 ms driver deadline and timer quantization.
    return capture.timing_valid && (int32_t)(capture.deadline_ms-now_ms)>=CAP_PROGRAM_GUARD_MS;
}

void fp2_mss_capture_set_generation(uint32_t generation) {
    capture.generation = generation;
}

void fp2_mss_capture_set_phase(const uint8_t *record, bool readable) {
    capture.phase_read = readable;
    if (readable) {
        memcpy(capture.phase_record, record, sizeof(capture.phase_record));
    }
}

static bool permitted_bank(void) {
    if (!capture.generation || capture.generation > FP2_RADAR_RELEASE_MAX) {
        return false;
    }
    uint32_t record[2];
    fp2_mss_flash_read_mapped(fp2_radar_release_record(capture.generation), record, sizeof(record));
    // Require a release-A boot receipt, never a factory boot or the bank being consumed.
    return record[0] == 0 && record[1] == UINT32_MAX;
}

static bool confirm_read(void *context,uint32_t address,void *bytes,size_t count) {
    (void)context;
    fp2_mss_flash_read_mapped(address,bytes,count);return true;
}
static bool confirm_word(void *context,uint32_t address) {
    (void)context;
    if (address!=fp2_radar_release_record(capture.generation)+FP2_RADAR_RELEASE_CONFIRM) return false;
    const uint8_t zero[8]={0};
    bool readable=true;
    capture.issued=true;++capture.programs;
    const bool ok=fp2_mss_flash_program_erased_page(address,zero,8,&readable);
    capture.readable=readable;return ok;
}

void fp2_mss_capture_receive(const Fp2RadarCaptureRequest *request) {
    if (capture.phase == CAP_IDLE) {
        capture.request = *request;
        capture.phase = CAP_PENDING;
        capture.decision_wait_ms=0;
    } else {
        ++capture.counters[6];capture.counter_dirty=true;
    }
}

bool fp2_mss_capture_busy(void) {
    return capture.phase != CAP_IDLE || capture.writing || capture.measuring;
}

static void report(Fp2RadarHostLink *host, unsigned field, uint32_t value) {
    fp2_radar_host_capture_report(host, FP2_RADAR_CAPTURE_REPORT_BASE + field, value);
}

static bool start_compact(uint32_t frame,uint32_t events,uint32_t clock,uint32_t bytes,unsigned cls) {
    capture.staged_bytes=bytes;capture.selected_class=(uint8_t)cls;
    const bool ready=fp2_capture_store_compact(&capture.store,port,compact_extents,
        sizeof(compact_extents)/sizeof(*compact_extents),frame,events,clock,bytes,read_staged);
    const uint32_t timing[]={FP2_CAPTURE_TIMING_MAGIC,capture.max_serviced_gap,0,capture.max_delivery_gap};
    memcpy(capture.store.header.reserved+40,timing,sizeof(timing));
    capture.writing=ready;capture.background=true;capture.compact=true;
    capture.written=capture.reported=0;
    return ready;
}

void fp2_mss_capture_poll(Fp2RadarMailbox *mailbox,Fp2RadarHostLink *host,
    uint32_t now_ms,bool flash_busy) {
    capture.issued=false;capture.staged_now=false;
    if(!capture.counter_loaded && !flash_busy) {
        counters_load();
        capture.readable=fp2_mss_flash_map_read();
        capture.permission=capture.counter_loaded && permitted_bank();
    }
    if (now_ms-capture.counter_report_ms>=1000) {
        capture.counter_report_ms=now_ms;
        for (unsigned i=0;i<8;++i) report(host,0x10+i,capture.counters[i]);
        report(host,0x18,capture.last_frame);report(host,0x19,capture.event_frame);
        report(host,0x1a,capture.event_bits);report(host,0x1b,capture.last_raw);
        report(host,0x1c,capture.counter_full || !capture.counter_loaded);report(host,0x1d,capture.confirmed);
        report(host,0x1e,capture.compact_taken);report(host,0x1f,capture.spaced);
        report(host,0x2d,capture.max_delivery_gap);report(host,0x2e,capture.max_serviced_gap);
        report(host,0x2f,FP2_RADAR_CAPTURE_RAW?1u:0u);
        report(host,0x20,capture.reset_cause);report(host,0x21,capture.prior_stage);
        report(host,0x22,capture.prior_ms);report(host,0x23,capture.prior_frame);
        report(host,0x24,capture.prior_boot);
        report(host,0x25,(capture.reset_cause_valid?1u:0u)|(capture.prior_valid?2u:0u));
        if (capture.histogram_valid && (!capture.histogram_reported ||
            capture.reported_histogram_minute!=capture.completed_minute)) {
            report(host,0x26,capture.completed_minute);
            for (unsigned i=0;i<6;++i) report(host,0x27+i,capture.completed_histogram[i]);
            capture.reported_histogram_minute=capture.completed_minute;capture.histogram_reported=true;
        }
    }
    if (!capture.announced) {
        report(host, 0, 0);  // Ready.
        report(host, 2, extents[0].start);
        report(host, 6, FP2_RADAR_CAPTURE_RAW?3:0);
        report(host, 7, 13);
        capture.announced = true;
    }

    if(capture.phase==CAP_PENDING && capture.last_frame==capture.request.frame_number) {
        Fp2RadarCaptureHeader h;
        const bool ready=capture.permission && read_dss(NULL,capture.request.snapshot_address,&h,sizeof(h)) &&
            h.magic==FP2_CAPTURE_MAGIC && h.frame_number==capture.request.frame_number;
        if(ready) {
            uint32_t timing[4];memcpy(timing,h.reserved+40,sizeof(timing));
            if(timing[0]==FP2_CAPTURE_TIMING_MAGIC) {
                if(timing[1]>capture.max_serviced_gap)capture.max_serviced_gap=timing[1];
                // Mailbox/CPU slack is conservative; the per-page driver is separately bounded.
                capture.deadline_ms=capture.frame_received_ms+(timing[2]<CAP_FRAME_DEADLINE_MS?CAP_FRAME_DEADLINE_MS-timing[2]:0);
                capture.timing_valid=capture.frame_received && timing[2]<CAP_FRAME_DEADLINE_MS;
            }
            if(capture.wait_gap && capture.last_frame!=capture.store.header.frame_number) {
                fp2_capture_store_finish_gap(&capture.store,capture.observed_ms-capture.raw_observed_ms,
                                             capture.max_serviced_gap);
                capture.wait_gap=false;capture.background=true;
            }
        }
        uint32_t events=capture.event_bits;capture.event_bits=0;
        const bool idle=ready && h.reason==FP2_CAPTURE_IDLE && !(capture.raw_seen&1);
        if(idle)events|=FP2_CAPTURE_EVENT_BASELINE;
        const unsigned cls=(events&FP2_CAPTURE_EVENT_PRESENCE)?0:(events&FP2_CAPTURE_EVENT_FALL)?1:
                           ((events&FP2_CAPTURE_EVENT_BASELINE) || idle)?2:3;
        const unsigned limit=cls==3?1:4;
        const bool selected=(events&(FP2_CAPTURE_EVENT_PRESENCE|FP2_CAPTURE_EVENT_FALL|
                                    FP2_CAPTURE_EVENT_BASELINE|FP2_CAPTURE_EVENT_UNCONFIRMED))!=0;
        unsigned reserved=capture.class_count[cls];
        if(capture.writing && capture.compact && capture.selected_class==cls)++reserved;
        if(capture.queued.valid && capture.queued.cls==cls)++reserved;
        const bool quota=selected && (reserved>=limit ||
            (capture.last_class_ms[cls] && now_ms-capture.last_class_ms[cls]<1800000u));
        bool raw=false,sample=false;
#if FP2_RADAR_CAPTURE_RAW
        sample=capture.raw_seen==7 && capture.raw_count<3 && now_ms-capture.last_raw_ms>=7200000u;
        raw=sample || idle || ((events&FP2_CAPTURE_EVENT_BIRTH) && !(capture.raw_seen&2)) ||
            ((events&FP2_CAPTURE_EVENT_PRESENCE) && !(capture.raw_seen&4));
#endif
        const bool wanted=idle || sample || selected;
        capture.ack=(Fp2RadarCaptureAck){FP2_CAPTURE_ACK,capture.request.frame_number,FP2_CAPTURE_MORE,0};
        capture.phase=CAP_ACK;
        if(wanted && quota && !raw)++capture.spaced;
        else if(wanted && ready && !capture.failed) {
            if(capture.queued.valid || (raw && capture.writing)) {
                ++capture.counters[6];capture.counter_dirty=true;
            } else if(!raw) {
                // Copy once while the causal checkpoint is stable, then release the
                // DSS. Flash reads only this buffer while the live recorder advances.
                const bool enough=!capture.measuring || (capture.timing_valid &&
                    (int32_t)(capture.deadline_ms-now_ms)>=CAP_STAGE_GUARD_MS);
                const unsigned stage=capture.writing?1-capture.stage:capture.stage;
                fp2_mss_flight_freeze(capture.request.frame_number,events,capture.counters);
                const uint32_t bytes=fp2_mss_flight_bytes();
                if(enough && bytes<=sizeof(staged[stage]) &&
                    fp2_mss_flight_read(NULL,0,staged[stage],bytes)) {
                    capture.staged_now=true;
                    if(capture.writing) {
                        capture.queued.bytes=bytes;capture.queued.frame=capture.request.frame_number;
                        capture.queued.events=events;capture.queued.clock=now_ms;
                        capture.queued.cls=(uint8_t)cls;capture.queued.valid=true;
                    } else if(!start_compact(capture.request.frame_number,events,now_ms,bytes,cls)) {
                        ++capture.counters[7];capture.counter_dirty=true;
                    }
                } else {++capture.counters[6];capture.counter_dirty=true;}
            } else {
                fp2_mss_flight_freeze(capture.request.frame_number,events,capture.counters);
                capture.writing=fp2_capture_store_begin(&capture.store,port,raw_extents,
                    sizeof(raw_extents)/sizeof(*raw_extents),&capture.request,now_ms) &&
                    fp2_capture_store_attach(&capture.store,fp2_mss_flight_bytes(),fp2_mss_flight_read,NULL);
                capture.store.header.reason=idle?FP2_CAPTURE_IDLE:events?FP2_CAPTURE_MSS_EVENT:FP2_CAPTURE_FOLLOWUP;
                capture.store.header.flags|=FP2_CAPTURE_BLOCKING_RAW;
                memcpy(capture.store.header.reserved,&capture.request.frame_number,4);
                memcpy(capture.store.header.reserved+4,&events,4);
                if(capture.phase_read){capture.store.header.flags|=1;memcpy(capture.store.header.phase_record,capture.phase_record,98);}
                capture.raw_observed_ms=capture.observed_ms;capture.background=false;capture.compact=false;
                capture.written=capture.reported=0;
                if(capture.writing)capture.phase=CAP_IDLE; // Explicit blocking mode retains the source.
                else {++capture.counters[7];capture.counter_dirty=true;}
            }
        }
        if(capture.writing && !capture.queued.valid && capture.written==0) {
            report(host,0,1);report(host,1,capture.store.header.frame_number);
            report(host,5,capture.compact?5:capture.store.header.reason);
        }
    } else if(capture.phase==CAP_PENDING) {
        if(!capture.decision_wait_ms)capture.decision_wait_ms=now_ms;
        if(now_ms-capture.decision_wait_ms>=50) {
            capture.ack=(Fp2RadarCaptureAck){FP2_CAPTURE_ACK,capture.request.frame_number,FP2_CAPTURE_FAILED,0};
            capture.phase=CAP_ACK;++capture.counters[7];capture.counter_dirty=true;
        }
    }
    if(capture.phase==CAP_ACK && fp2_radar_mailbox_send(mailbox,FP2_CAPTURE_CHANNEL,
        (const uint8_t *)&capture.ack,sizeof(capture.ack)))capture.phase=CAP_IDLE;

    if(!flash_busy && !capture.staged_now && flash_available(now_ms)) {
        if(!capture.confirmed && capture.processed>=2 && capture.generation) {
            capture.confirmed=fp2_radar_confirm_release(confirm_read,confirm_word,NULL,capture.generation);
        }
        if(capture.issued)return;
        if(capture.writing && !capture.wait_gap) {
            const unsigned status=fp2_capture_store_poll_page(&capture.store,port,program_page);
            if(capture.written-capture.reported>=65536){capture.reported=capture.written;report(host,3,capture.written);}
            if(status==FP2_CAPTURE_STORE_RELEASE) {
                capture.wait_gap=true;
                capture.ack=(Fp2RadarCaptureAck){FP2_CAPTURE_ACK,capture.store.header.frame_number,FP2_CAPTURE_MORE,0};
                capture.phase=CAP_ACK;
            } else if(status!=FP2_CAPTURE_STORE_BUSY) {
                if(status==FP2_CAPTURE_STORE_DONE) {
                    capture.checkpoint_stage=FP2_CAPTURE_CHECKPOINT_FLASH_COMPLETE;capture.checkpoint_ms=now_ms;
                    ++capture.counters[4];capture.counter_dirty=true;
                    if(capture.compact) {
                        ++capture.compact_taken;++capture.class_count[capture.selected_class];
                        capture.last_class_ms[capture.selected_class]=now_ms;capture.last_compact_ms=now_ms;
                        if(capture.store.header.reason==FP2_CAPTURE_IDLE)capture.raw_seen|=1;
                    } else {
                        capture.last_raw=capture.store.header.frame_number;capture.last_raw_ms=now_ms;++capture.raw_count;
                        uint32_t bits;memcpy(&bits,capture.store.header.reserved+4,4);
                        if(capture.store.header.reason==FP2_CAPTURE_IDLE)capture.raw_seen|=1;
                        if(bits&FP2_CAPTURE_EVENT_BIRTH)capture.raw_seen|=2;
                        if(bits&FP2_CAPTURE_EVENT_PRESENCE)capture.raw_seen|=4;
                    }
                    report(host,2,capture.store.address);report(host,3,capture.written);
                    report(host,4,capture.store.header.payload_crc32);report(host,0,2);
                } else {
                    ++capture.counters[status==FP2_CAPTURE_STORE_FULL?5:7];capture.counter_dirty=true;
                    if(status==FP2_CAPTURE_STORE_FAILED)capture.failed=true;
                }
                capture.writing=false;
                if(capture.queued.valid) {
                    capture.stage=1-capture.stage;
                    start_compact(capture.queued.frame,capture.queued.events,capture.queued.clock,
                                  capture.queued.bytes,capture.queued.cls);
                    capture.queued.valid=false;
                }
            }
        } else if(!capture.counter_full) {
            counters_poll();
        }
    }
}
