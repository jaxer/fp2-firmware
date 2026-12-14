#include "radar.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static Fp2RadarTrackLifecycle observed(float x, float y, uint8_t slot) {
    return (Fp2RadarTrackLifecycle){.state={x,y,0.2f,0}, .origin_x=x-0.1f, .origin_y=y,
        .visibility_origin_x=x, .visibility_origin_y=y, .age=10, .movement_passes=8,
        .observed_passes=8, .dynamic_support=4, .static_support=5,
        .peak_dynamic_support=4, .peak_static_support=6,
        .slot=slot, .status=252, .counted=true
    };
}

static void confirmation(void) {
    Fp2RadarFrameConfig config;
    fp2_radar_default_frame_config(&config, 0.1f);
    Fp2RadarTrackLifecycle tracks[2]={observed(0,2,0),observed(0,4,1)};
    tracks[0].confirmed=true;
    tracks[1].counted=false;
    uint8_t startup=0;
    bool cleared=false;
    const bool confirmed=fp2_radar_confirm_track(tracks,2,1,&config.room,&startup,&cleared);
    assert(!confirmed && !tracks[1].counted);
    tracks[1]=observed(0,4,1);
    tracks[1].observed_passes=2;
    assert(!fp2_radar_confirm_track(tracks,2,1,&config.room,&startup,&cleared));
    tracks[1]=observed(0,4,1);
    tracks[1].missed_passes=1;
    assert(!fp2_radar_confirm_track(tracks,2,1,&config.room,&startup,&cleared));
    uint8_t mask[FP2_RADAR_MASK_BYTES];
    memset(mask,255,sizeof(mask));
    tracks[1]=observed(0,4,1);
    config.room.fallback_mask=mask;
    assert(!fp2_radar_confirm_track(tracks,2,1,&config.room,&startup,&cleared));
}

static void prepare(Fp2RadarFrameTracker *tracker, Fp2RadarFrameConfig *config, unsigned count) {
    fp2_radar_default_frame_config(config,0.1f);
    fp2_radar_init_frame_tracker(tracker);
    Fp2RadarTrackPool *pool=&tracker->tracks;
    pool->active_count=(uint8_t)count;
    pool->free_count=(uint8_t)(FP2_RADAR_TRACK_SLOTS-count);
    pool->lifecycle.startup_hold=0;
    pool->lifecycle.counted_tracks=(uint16_t)count;
    for (unsigned i=0;i<count;++i) {
        pool->active[i]=observed(0,2+2*(float)i,(uint8_t)i);
        pool->active[i].confirmed=true;
        Fp2RadarTrackEstimate *e=&pool->estimates[i];
        e->filter.covariance=config->initial_covariance;
        e->history=(Fp2RadarTrackSupportHistory){.windows={80,200,400,2000,80}};
        memset(e->history.passes,255,sizeof(e->history.passes));
        e->id=(uint8_t)(i+1); e->persistence=50; e->reference_window=80;
        memcpy(e->filter.state,pool->active[i].state,sizeof(e->filter.state));
        memcpy(e->alternate_state,pool->active[i].state,sizeof(e->alternate_state));
        memcpy(e->report_cache,pool->active[i].state,sizeof(e->report_cache));
    }
}

static void coast(void) {
    Fp2RadarFrameTracker tracker;
    Fp2RadarFrameConfig config;
    Fp2RadarFrameWorkspace workspace={0};
    prepare(&tracker,&config,1);
    tracker.tracks.active[0].state[2]=1;
    tracker.tracks.active[0].state[3]=0;
    const Fp2RadarFrameDescriptor descriptor={.frame_number=2};
    assert(fp2_radar_process_frame(&tracker,&config,&descriptor,NULL,NULL,&workspace,NULL,NULL));
    assert(tracker.tracks.active[0].state[0]==0);
    assert(tracker.tracks.active[0].state[2]==0);
}

static void periodic_guard(void) {
    Fp2RadarFrameTracker tracker;
    Fp2RadarFrameConfig config;
    Fp2RadarFrameWorkspace workspace={0};
    fp2_radar_default_frame_config(&config,0.1f);
    fp2_radar_init_frame_tracker(&tracker);
    Fp2RadarPoint bank[7];
    for (unsigned i=0;i<7;++i) bank[i]=(Fp2RadarPoint){.range=3,.radial_velocity=0.2f,.snr=1000};
    Fp2RadarFrameDescriptor descriptor={.frame_number=10,.dynamic_count=3,.static_count=4};
    assert(fp2_radar_process_frame(&tracker,&config,&descriptor,bank,NULL,&workspace,NULL,NULL));
    assert(tracker.tracks.active_count==1);
    descriptor.frame_number=11;
    assert(fp2_radar_process_frame(&tracker,&config,&descriptor,bank,NULL,&workspace,NULL,NULL));
    assert(tracker.tracks.active_count==1);
    fp2_radar_init_frame_tracker(&tracker);
    config.update.motion_guard=true;
    assert(fp2_radar_process_frame(&tracker,&config,&descriptor,bank,NULL,&workspace,NULL,NULL));
    assert(tracker.tracks.active_count==0);
}

static void bootstrap_range_order(void) {
    Fp2RadarFrameConfig config;
    fp2_radar_default_frame_config(&config,.1f);
    config.room.placement=2;
    Fp2RadarPreparedPoint points[26];
    Fp2RadarPointAssociation owners[26];
    for (unsigned k=0;k<2;++k) for(unsigned j=0;j<12;++j) {
        const unsigned index=j<4?k*4+j:9+k*8+j-4;
        points[index]=(Fp2RadarPreparedPoint){.cartesian={.x=k?2.5f:1.0f,.y=k?1.3f:1.0f},
            .polar={.range=k?2.0f:3.2f,.snr=500},.classification=FP2_RADAR_POINT_UNASSIGNED};
        owners[index]=(Fp2RadarPointAssociation){.owner=FP2_RADAR_POINT_UNASSIGNED};
    }
    // This closest return is ineligible; range priority cannot admit a singleton.
    points[8]=points[25]=(Fp2RadarPreparedPoint){.cartesian={.x=3.8f,.y=.2f},
        .polar={.range=.3f,.snr=500},.classification=FP2_RADAR_POINT_UNASSIGNED};
    owners[8]=owners[25]=(Fp2RadarPointAssociation){.owner=FP2_RADAR_POINT_UNASSIGNED};
    const Fp2RadarPointPass pass={.dynamic_count=9,.static_count=17,.birth_range_reference=0};
    Fp2RadarTrackSeed seed;
    uint8_t cooldown=0;
    assert(fp2_radar_select_track_seed(points,owners,&pass,NULL,0,&config.room,&config.birth,
                                       true,255,&cooldown,&seed));
    assert(seed.state[0]<2.0f);
}

int main(void) {
    confirmation();coast();periodic_guard();bootstrap_range_order();
    printf("frame tracker contracts passed\n");
}
