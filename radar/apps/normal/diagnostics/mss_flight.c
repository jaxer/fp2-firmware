#include "mss_flight.h"
#include <string.h>

// Maintenance contract: image-specific ARM state, not a host-portable struct
// dump. Call before() before the decision and after() after report decisions;
// the latest pre-frame shadow plus reverse undo rows recover older inputs.
// undo(false) must measure without mutation; reserve the maximum outcome size
// before undo(true) appends old bytes and advances the shadow. Reordering those
// steps loses the preceding checkpoint when the ring wraps. Padding, span order
// and callbacks/pointers are part of this raw ABI; do not normalize them or cast
// it as a 64-bit host layout. ABI/schema edits require a versioned capture and
// matching ARM replay image. test_mss_flight.py checks reverse recovery,
// wrapped reads and ARM replay; real-event replay checks retained decisions.

_Static_assert(sizeof(Fp2RadarFrameTracker)+sizeof(Fp2RadarFrameConfig)+sizeof(Fp2RadarHostLink)+
    16*sizeof(Fp2RadarPosture)+16*sizeof(Fp2RadarPersonTrack)+
    sizeof(Fp2RadarBackgroundCell)*FP2_RADAR_BACKGROUND_CELLS+1024<=FP2_FLIGHT_SHADOW,
    "MSS flight checkpoint capacity: review after tracker/config changes");
#ifdef __arm__
extern uint8_t __data_start[], __data_end[];
#endif
static struct {
    uint8_t shadow[FP2_FLIGHT_SHADOW], ring[FP2_FLIGHT_RING];
    Fp2FlightHeader header;
    Fp2FlightReplay replay;
    Fp2FlightRow pending;
    const uint8_t *sources[FP2_FLIGHT_SPANS];
    uint32_t head, used, pending_at, before_active;
    uint8_t before_ids[16];
    bool initialized, pending_ready;
} flight;

static void ring_copy(uint32_t at, void *buffer, size_t count, bool write) {
    uint8_t *bytes=buffer;
    for (size_t i=0;i<count;++i) {
        if (write) flight.ring[(at+i)%FP2_FLIGHT_RING]=bytes[i];
        else bytes[i]=flight.ring[(at+i)%FP2_FLIGHT_RING];
    }
}
static void append(const void *bytes, size_t count) {
    ring_copy(flight.head+flight.used,(void *)bytes,count,true);
    flight.used+=(uint32_t)count;
}
static uint32_t active(const Fp2RadarFrameTracker *tracker, uint8_t ids[16]) {
    uint32_t bits=0;
    memset(ids,255,16);
    for (unsigned i=0;i<tracker->tracks.active_count;++i) {
        const uint8_t id=tracker->tracks.active[i].slot;
        if (id<16) { bits|=1u<<id; ids[id]=tracker->tracks.estimates[id].id; }
    }
    return bits;
}
static void decision(const Fp2FlightReplay *r, Fp2FlightRow *row, Fp2RadarTrack *tracks) {
    row->count=r->workspace->report.count;
    row->occupied=r->host->room_occupied;
    row->zones=0;
    for (size_t i=0;i<r->host->zone_count;++i)
        if (r->host->zones[i].occupied && r->host->zones[i].id<32)
            row->zones|=1u<<r->host->zones[i].id;
    row->active=active(r->tracker,row->ids);
    memcpy(tracks,r->workspace->report.tracks,row->count*sizeof(*tracks));
}
static void discard(void *context, const uint8_t *bytes, size_t count) {
    (void)context; (void)bytes; (void)count;
}
// Deliberately referenced from the flight header so --gc-sections retains the
// exact ARM replay seam in the capture image. No device I/O is called here.
bool fp2_mss_flight_replay(const Fp2FlightReplay *r) {
    r->host->write=discard;
    r->host->deferred_reports=NULL;
    Fp2RadarFrameDescriptor frame={0,r->row->dynamic_count,r->row->static_count,r->row->frame};
    if (!fp2_radar_process_frame(r->tracker,r->config,&frame,r->points,(r->row->report&4u)?r->background:NULL,
            r->workspace,fp2_radar_host_track_event,r->host)) return false;
    if (r->row->report&1u) fp2_radar_host_frame_report(r->host,&r->workspace->report);
    decision(r,r->result,r->tracks);
    return true;
}

static uint32_t undo(bool write) {
    uint32_t offset=0,bytes=0;
    for (unsigned s=0;s<FP2_FLIGHT_SPANS;++s) {
        const uint8_t *from=flight.sources[s];
        const uint32_t length=flight.header.spans[s].bytes;
        for (uint32_t i=0;i<length;) {
            if (from[i]==flight.shadow[offset+i]) { ++i; continue; }
            const uint32_t start=i++;
            while (i<length && from[i]!=flight.shadow[offset+i] && i-start<65535) ++i;
            const uint16_t span[2]={(uint16_t)(offset+start),(uint16_t)(i-start)};
            if (write) { append(span,sizeof(span)); append(flight.shadow+offset+start,i-start); }
            bytes+=4+i-start;
        }
        if (write) memcpy(flight.shadow+offset,from,length);
        offset+=length;
    }
    return bytes;
}
void fp2_mss_flight_before(Fp2RadarFrameTracker *tracker, Fp2RadarFrameConfig *config,
    Fp2RadarHostLink *host, Fp2RadarFrameWorkspace *workspace,
    const Fp2RadarBackgroundCell *background, Fp2RadarPosture *posture,
    Fp2RadarPersonTrack *person, const Fp2RadarFrameDescriptor *frame,
    const Fp2RadarPoint *points, uint32_t clock_ms, bool report) {
    flight.pending_ready=false;
    const void *sources[FP2_FLIGHT_SPANS]={tracker,config,host,posture,person,background,NULL,NULL};
#ifdef __arm__
    sources[6]=__data_start;
#endif
    uint32_t lengths[FP2_FLIGHT_SPANS]={sizeof(*tracker),sizeof(*config),sizeof(*host),
        sizeof(*posture)*16,sizeof(*person)*16,background?sizeof(*background)*FP2_RADAR_BACKGROUND_CELLS:0,0,0};
#ifdef __arm__
    lengths[6]=(uint32_t)(__data_end-__data_start);
#endif
    uint32_t total=0;
    for (unsigned i=0;i<FP2_FLIGHT_SPANS;++i) {
        flight.sources[i]=sources[i];
        flight.header.spans[i]=(Fp2FlightSpan){(uint32_t)(uintptr_t)sources[i],lengths[i]};
        total+=lengths[i];
    }
    // Build-time MSS size changes must never silently corrupt RAM.
    if (total>FP2_FLIGHT_SHADOW || frame->dynamic_count+frame->static_count>130) return;
    if (total!=flight.header.state_bytes) flight.initialized=false;
    flight.header.state_bytes=total;
    flight.header.tracker=(uint32_t)(uintptr_t)tracker;
    flight.header.config=(uint32_t)(uintptr_t)config;
    flight.header.host=(uint32_t)(uintptr_t)host;
    flight.header.workspace=(uint32_t)(uintptr_t)workspace;
    flight.header.background=(uint32_t)(uintptr_t)background;
    flight.header.model=(uint32_t)(uintptr_t)config->person_model;
    flight.header.model_bytes=config->person_model?sizeof(*config->person_model):0;
    flight.replay=(Fp2FlightReplay){tracker,config,host,workspace,background,NULL,NULL,NULL,NULL};
    flight.before_active=active(tracker,flight.before_ids);
    uint32_t delta=flight.initialized?undo(false):0;
    const uint32_t input=(frame->dynamic_count+frame->static_count)*sizeof(*points);
    const uint32_t maximum=sizeof(Fp2FlightRow)+input+16*sizeof(Fp2RadarTrack);
    if (!flight.initialized || delta+maximum>FP2_FLIGHT_RING) {
        flight.used=flight.head=flight.header.frames=0;
        delta=0;
    }
    while (flight.used && flight.used+delta+maximum>FP2_FLIGHT_RING) {
        uint32_t size;
        ring_copy(flight.head,&size,4,false);
        flight.head=(flight.head+size)%FP2_FLIGHT_RING;
        flight.used-=size;
        --flight.header.frames;
    }
    flight.pending=(Fp2FlightRow){.undo_bytes=delta,.frame=frame->frame_number,
        .dynamic_count=frame->dynamic_count,.static_count=frame->static_count,
        .clock_ms=clock_ms,.report=(report?1u:0u)|(background?4u:0u)};
    flight.pending_at=flight.head+flight.used;
    append(&flight.pending,sizeof(flight.pending));
    if (delta) undo(true);
    else {
        uint32_t offset=0;
        for (unsigned i=0;i<FP2_FLIGHT_SPANS;++i) {
            memcpy(flight.shadow+offset,flight.sources[i],lengths[i]);offset+=lengths[i];
        }
    }
    append(points,input);
    flight.initialized=flight.pending_ready=true;
}
uint32_t fp2_mss_flight_after(bool processed) {
    if (!flight.pending_ready) return 0;
    flight.pending_ready=false;
    Fp2RadarTrack tracks[16];
    decision(&flight.replay,&flight.pending,tracks);
    uint32_t events=0;
    if ((flight.pending.active&~flight.before_active)!=0) events|=FP2_CAPTURE_EVENT_BIRTH;
    for (unsigned i=0;i<16;++i)
        if ((flight.pending.active&(1u<<i)) && flight.pending.ids[i]!=flight.before_ids[i]) events|=FP2_CAPTURE_EVENT_BIRTH;
    uint32_t host_offset=flight.header.spans[0].bytes+flight.header.spans[1].bytes;
    const uint8_t *previous=flight.shadow+host_offset;
    bool occupied;
    memcpy(&occupied,previous+offsetof(Fp2RadarHostLink,room_occupied),sizeof(occupied));
    if (!occupied && flight.pending.occupied) events|=FP2_CAPTURE_EVENT_PRESENCE;
    if (occupied && !flight.pending.occupied) events|=FP2_CAPTURE_EVENT_FALL;
    uint32_t zones=0;
    const uint8_t count=previous[offsetof(Fp2RadarHostLink,zone_count)];
    for (size_t i=0;i<count && i<FP2_RADAR_MAX_ZONES;++i) {
        const uint8_t *zone=previous+offsetof(Fp2RadarHostLink,zones)+i*sizeof(Fp2RadarZone);
        const uint8_t id=zone[offsetof(Fp2RadarZone,id)];
        memcpy(&occupied,zone+offsetof(Fp2RadarZone,occupied),sizeof(occupied));
        if (occupied && id<32) zones|=1u<<id;
    }
    if (zones!=flight.pending.zones) events|=FP2_CAPTURE_EVENT_ZONE;
    flight.pending.events=events;
    if (!processed) flight.pending.report|=2; // Unsupported/rejected input is explicit.
    append(tracks,flight.pending.count*sizeof(*tracks));
    flight.pending.bytes=flight.head+flight.used-flight.pending_at;
    ring_copy(flight.pending_at,&flight.pending,sizeof(flight.pending),true);
    ++flight.header.frames;
    flight.header.last_frame=flight.pending.frame;
    Fp2FlightRow first;
    ring_copy(flight.head,&first,sizeof(first),false);
    flight.header.first_frame=first.frame;
    return events;
}
void fp2_mss_flight_freeze(uint32_t event_frame, uint32_t events, const uint32_t counters[8]) {
    flight.header.magic=FP2_FLIGHT_MAGIC;
    flight.header.version=1;
    flight.header.header_bytes=sizeof(flight.header);
    flight.header.ring_bytes=flight.used;
    flight.header.event_frame=event_frame;
    flight.header.event_bits=events;
    flight.header.replay_entry=(uint32_t)(uintptr_t)fp2_mss_flight_replay;
    memcpy(flight.header.counters,counters,sizeof(flight.header.counters));
    flight.header.bytes=sizeof(flight.header)+flight.header.state_bytes+flight.used+flight.header.model_bytes;
}
uint32_t fp2_mss_flight_bytes(void) { return (flight.header.bytes+7u)&~7u; }
bool fp2_mss_flight_read(void *context, uint32_t offset, void *output, size_t count) {
    (void)context;
    if (offset>fp2_mss_flight_bytes() || count>fp2_mss_flight_bytes()-offset) return false;
    uint8_t *to=output;
    while (count) {
        const uint8_t *from;
        uint32_t at=offset;
        size_t available;
        if (at<sizeof(flight.header)) {
            from=(const uint8_t *)&flight.header+at;available=sizeof(flight.header)-at;
        } else if ((at-=sizeof(flight.header))<flight.header.state_bytes) {
            from=flight.shadow+at;available=flight.header.state_bytes-at;
        } else if ((at-=flight.header.state_bytes)<flight.used) {
            const uint32_t position=(flight.head+at)%FP2_FLIGHT_RING;
            from=flight.ring+position;available=FP2_FLIGHT_RING-position;
            if (available>flight.used-at) available=flight.used-at;
        } else if ((at-=flight.used)<flight.header.model_bytes) {
            from=(const uint8_t *)flight.replay.config->person_model+at;
            available=flight.header.model_bytes-at;
        } else {
            memset(to,0,count);break;
        }
        if (available>count) available=count;
        memcpy(to,from,available);to+=available;offset+=(uint32_t)available;count-=available;
    }
    return true;
}
