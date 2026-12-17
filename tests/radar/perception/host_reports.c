#include "host_link.h"
#include "normal_attributes.h"
#include "radar_release_wire.h"
#include <assert.h>
#include <string.h>
typedef struct { size_t count; uint8_t frames[600][15]; } Sink;
static void record(void *context,const uint8_t *frame,size_t size) {
    Sink *sink=context; assert(size==15 && sink->count<600);
    memcpy(sink->frames[sink->count++],frame,size);
}
static void temperature(const Sink *sink,size_t index,uint8_t sequence,uint8_t operation,uint16_t value) {
    const uint8_t *frame=sink->frames[index];
    const uint8_t payload[]={1,0x28,1,(uint8_t)(value>>8),(uint8_t)value};
    assert(frame[3]==sequence && frame[4]==operation);
    assert(memcmp(frame+8,payload,sizeof(payload))==0);
}
static void collect_targets(void *context, const uint8_t *frame, size_t size) {
    if (size < 10 || frame[8] != 1 || frame[9] != (FP2_ATTR_TARGET_SNAPSHOT & 255)) return;
    assert(size == 30 && frame[13] == 1);
    const uint8_t *record = frame + 14;
    unsigned *count = context;
    if (*count < 2) {
        assert(record[5] == 0xff && record[6] == 0x9c); // -100 cm/s
        assert(record[7] == 0 && record[8] == 75);
    } else {
        assert(record[5] == 0 && record[6] == 0 && record[7] == 0 && record[8] == 0);
    }
    ++*count;
}

static void test_motion(void) {
    static Fp2RadarHostLink link;
    unsigned count = 0;
    fp2_radar_host_init(&link, FP2_RADAR_FIRMWARE_VERSION, collect_targets, &count);
    Fp2RadarTrack track = {.x = 1, .y = 2, .vx = -1, .vy = 0.75f};
    link.targets_enabled = true;
    assert(fp2_radar_host_tracks(&link, &track, 1) && count == 1);
    assert(fp2_radar_host_tracks(&link, &track, 1) && count == 2);
    track.vx = track.vy = 0;
    assert(fp2_radar_host_tracks(&link, &track, 1) && count == 3);
    // Count change on pass 1 reset the regular clock. Pass 6 is next due.
    for (unsigned pass = 4; pass <= 5; ++pass) {
        assert(fp2_radar_host_tracks(&link, &track, 1) && count == 3);
    }
    assert(fp2_radar_host_tracks(&link, &track, 1) && count == 4);
    link.targets_enabled = false;
    track.vx = 1;
    for (unsigned pass = 0; pass < 6; ++pass) {
        assert(fp2_radar_host_tracks(&link, &track, 1) && count == 4);
    }
}

int main(void) {
    test_motion();
    Sink sink={0}; Fp2RadarHostReportBuffer reports={0};
    Fp2RadarHostLink host={.write=record,.write_context=&sink,.next_sequence=7,.deferred_reports=&reports};
    fp2_radar_host_temperature(&host,false,0x1234);
    fp2_radar_host_temperature(&host,false,0x5678);
    assert(sink.count==0 && reports.size==14 && host.next_sequence==7);
    fp2_radar_host_temperature(&host,true,0x9abc);
    assert(sink.count==1 && host.next_sequence==7 && reports.size==14);
    temperature(&sink,0,4,4,0x9abc);
    fp2_radar_host_flush_reports(&host,&reports);
    assert(sink.count==3 && reports.size==0 && host.deferred_reports==NULL && host.next_sequence==9);
    temperature(&sink,1,7,5,0x1234); temperature(&sink,2,8,5,0x5678);
    sink.count=0; host.next_sequence=250; host.deferred_reports=&reports;
    for (unsigned i=0;i<586;++i) fp2_radar_host_temperature(&host,false,(uint16_t)i);
    assert(sink.count==586 && reports.size==0 && host.deferred_reports==NULL);
    for (unsigned i=0;i<586;++i) temperature(&sink,i,(uint8_t)(250+i),5,(uint16_t)i);
    fp2_radar_host_flush_reports(&host,&reports); assert(sink.count==586);
    fp2_radar_host_temperature(&host,false,586);
    assert(sink.count==587); temperature(&sink,586,(uint8_t)(250+586),5,586);
}
