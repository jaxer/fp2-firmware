// Isolated synthetic sequences, never sent to a device. Uses production tracker.
#include "mss_flight.h"
#include <string.h>
static Fp2RadarFrameTracker tracker;
static Fp2RadarFrameConfig config;
static Fp2RadarFrameWorkspace workspace;
static Fp2RadarHostLink host;
static Fp2RadarPosture posture[16];
static Fp2RadarPersonTrack person[16];
static unsigned births;
#ifndef __arm__
static uint8_t output[128*1024];
#endif
static void discard(void *c,const uint8_t *b,size_t n) {(void)c;(void)b;(void)n;}
void flight_test_init(void) {
    memset(&tracker,0,sizeof(tracker));memset(&workspace,0,sizeof(workspace));
    fp2_radar_init_frame_tracker(&tracker);
    fp2_radar_default_frame_config(&config,.1f);
    config.finish.departure.near_range=2;
    config.posture=posture;config.person_tracks=person;
    fp2_radar_host_init(&host,FP2_RADAR_FIRMWARE_VERSION,discard,NULL);
    host.zone_count=2;
    for (unsigned z=0;z<2;++z) {
        host.zones[z].id=(uint8_t)(z+1);
        for (unsigned row=0;row<20;++row) for (unsigned column=z*8;column<(z+1)*8;++column) {
            const unsigned bit=row*16+column;
            host.zones[z].raw[bit/8]|=(uint8_t)(0x80u>>(bit%8));
        }
        fp2_radar_expand_zone(host.zones[z].raw,host.zones[z].expanded,1);
    }
    config.room.zones=host.zones;config.room.zone_count=host.zone_count;
    births=0;
}
unsigned flight_test_step(unsigned frame,unsigned count) {
    Fp2RadarPoint points[130];memset(points,0,sizeof(points));
    for (unsigned i=0;i<(count?count+4:0);++i) points[i]=(Fp2RadarPoint){2.0f+(float)i*.01f,0,.2f,.4f,30};
    const Fp2RadarFrameDescriptor descriptor={0,count,count?4u:0u,frame};
    fp2_mss_flight_before(&tracker,&config,&host,&workspace,NULL,posture,person,
        &descriptor,points,frame*100,true);
    const bool ok=fp2_radar_process_frame(&tracker,&config,&descriptor,points,NULL,&workspace,fp2_radar_host_track_event,&host);
    if (ok) fp2_radar_host_frame_report(&host,&workspace.report);
    const unsigned events=fp2_mss_flight_after(ok);
    if (events&FP2_CAPTURE_EVENT_BIRTH) ++births;
    return events;
}
unsigned flight_test_freeze(void) {
    const uint32_t counters[8]={1,births,0,0,0,0,0,0};
    fp2_mss_flight_freeze(1,1,counters);
    const uint32_t n=fp2_mss_flight_bytes();
#ifndef __arm__
    if (!fp2_mss_flight_read(NULL,0,output,n)) return 0;
#endif
    return n;
}
#ifndef __arm__
const void *flight_test_output(void) {return output;}
#endif
