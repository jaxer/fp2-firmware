"""Real MSS/store scheduler against an isolated, worst-case timed NOR adapter."""

from pathlib import Path
import subprocess
import tempfile
import unittest

from tests.support import COMPONENT, FW, ROOT

FIXTURE = r"""
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
static void timed_page(uint32_t address,const uint8_t *bytes,size_t size);
static bool live_read(void *c,uint32_t offset,void *bytes,size_t size);
#define FP2_CAPTURE_TEST_PAGE timed_page
#define FP2_CAPTURE_TEST_FLIGHT_BYTES 96000
#define FP2_CAPTURE_TEST_FLIGHT_READ live_read
#define main capture_events_reference_main
#include "capture_events.c"
#undef main

static uint8_t live[96000], expected[2][96000];
static uint32_t now, accepted, previous_start, longest_gap;
static unsigned pages, total_pages, acknowledgements;
static bool timing_active, timing_present;
static void timed_page(uint32_t address,const uint8_t *bytes,size_t size) {
    (void)address;(void)bytes;(void)size;
    if (!timing_active) return;
    assert(timing_present); // No device timestamp: fail closed.
    assert(sent.frame_number==accepted); // ACK precedes every page.
    assert(now>=accepted*100+46 && now+8<=accepted*100+92);
    assert(++pages<=8);
    ++total_pages;
    // Real ARM driver's deadline is 7 ms (3 ms datasheet PP + bounded
    // erase-check/readback/status overhead). No erase port exists here.
    now+=8;
}
static bool live_read(void *c,uint32_t offset,void *bytes,size_t size) {
    (void)c;assert(offset+size<=sizeof(live));memcpy(bytes,live+offset,size);
    // Independently measured ARM flight-copy check reserves a 10 ms bound.
    if(timing_active)now+=10;
    return true;
}
static void accept(Fp2RadarMailbox *mailbox,Fp2RadarHostLink *host,unsigned number,
                   unsigned events,bool timing) {
    accepted=number;now=number*100+46;pages=0;timing_present=timing;
    if(previous_start && number*100-previous_start>longest_gap)longest_gap=number*100-previous_start;
    previous_start=number*100;
    for(unsigned i=0;i<sizeof(live);++i)live[i]=(uint8_t)(number+i*17);
    if(number==10 || number==11)memcpy(expected[number-10],live,sizeof(live));
    Fp2RadarCaptureHeader h={.magic=FP2_CAPTURE_MAGIC,.version=1,.header_bytes=512,
        .record_bytes=512,.frame_number=number};
    if(timing){const uint32_t t[]={FP2_CAPTURE_TIMING_MAGIC,100,46,0};memcpy(h.reserved+40,t,sizeof(t));}
    memcpy(dss_l2,&h,sizeof(h));
    fp2_mss_capture_begin_frame(now);
    fp2_mss_capture_observe(2,now);
    fp2_mss_capture_events(number,events);
    const Fp2RadarCaptureRequest r={FP2_CAPTURE_MAGIC,0x7e0000,number,0x20000000};
    fp2_mss_capture_receive(&r);
    const unsigned before=total_pages;
    fp2_mss_capture_poll(mailbox,host,now,false);
    assert(sent.frame_number==number && sent.status==FP2_CAPTURE_MORE && capture.phase==CAP_IDLE);
    ++acknowledgements;
    if(events && (number==10 || number==11))assert(total_pages==before);
    // RF acquisition and processing occupy [start,start+46); the firmware
    // can poll only the remaining idle interval, with the hard PP time charged.
    while(now<number*100+100){
        const uint32_t prior=now;
        fp2_mss_capture_poll(mailbox,host,now,false);
        if(prior==now)++now;
    }
    if(!timing)assert(total_pages==before);
}
int main(void) {
    memset(flash,255,sizeof(flash));
    const uint32_t bundle[]={0x52325046,1,0xfffffffe,0x52325046};
    const uint32_t arm[]={0,0xffffffff,0,0,0,0};
    memcpy(flash+0x550000,bundle,sizeof(bundle));memcpy(flash+0x540000,arm,sizeof(arm));
    Fp2RadarMailbox mailbox={0};Fp2RadarHostLink host={0};
    fp2_mss_capture_set_generation(1);fp2_mss_capture_boot(7);
    for(unsigned i=0;i<40;++i)fp2_mss_capture_poll(&mailbox,&host,i,false);
    assert(!capture.counter_word && !capture.counter_dirty);
    fp2_mss_capture_measurement();timing_active=true;
    accept(&mailbox,&host,10,FP2_CAPTURE_EVENT_PRESENCE,true);
    assert(capture.writing && !capture.queued.valid);
    accept(&mailbox,&host,11,FP2_CAPTURE_EVENT_FALL,true);
    assert(capture.writing && capture.queued.valid);
    const unsigned skipped=capture.counters[6];
    accept(&mailbox,&host,12,FP2_CAPTURE_EVENT_BASELINE,true);
    assert(capture.counters[6]==skipped+1); // Both RAM snapshots occupied.
    for(unsigned i=13;i<=300;++i)accept(&mailbox,&host,i,0,i!=30);
    assert(!capture.writing && !capture.queued.valid && capture.compact_taken==2);
    assert(longest_gap==100 && capture.max_serviced_gap==100);
    assert(acknowledgements==291 && total_pages>700);
    for(unsigned slot=0;slot<2;++slot){
        const uint32_t at=0x1c9000+slot*0x20000;
        Fp2RadarCaptureHeader h;memcpy(&h,flash+at,sizeof(h));
        assert(h.magic==FP2_CAPTURE_COMPACT_MAGIC && h.frame_number==10+slot);
        assert(h.record_bytes==512+sizeof(live));
        assert(!memcmp(flash+at+512,expected[slot],sizeof(live)));
        assert(h.payload_crc32==~fp2_capture_crc32(UINT32_MAX,expected[slot],sizeof(live)));
        const uint32_t crc=h.header_crc32;h.header_crc32=0;
        assert(crc==~fp2_capture_crc32(UINT32_MAX,&h,sizeof(h)));
    }
    puts("100 ms cadence, 8 ms/page, <=8 pages/frame, ACK before programs, immutable queued snapshots, missing timing closed: pass");
    return 0;
}
"""


class CaptureSchedulerTests(unittest.TestCase):
    def test_two_snapshots_are_exact_and_flash_stays_inside_idle_windows(self):
        with tempfile.TemporaryDirectory(prefix="capture-scheduler-") as name:
            directory = Path(name)
            fixture = directory / "scheduler.c"
            fixture.write_text(FIXTURE)
            exe = directory / "scheduler"
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-pedantic",
                    "-DFP2_RADAR_CAPTURE",
                    *FW.include_flags(),
                    "-I" + str(Path(__file__).parent),
                    "-I" + str(COMPONENT),
                    str(fixture),
                    str(FW / "radar_capture_store.c"),
                    str(ROOT / "loader/core/release.c"),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([exe], check=True)


RAW_FIXTURE = r"""
#define main capture_events_reference_main
#include "capture_events.c"
#undef main
int main(void) {
    memset(flash,255,sizeof(flash));
    const uint32_t arm[]={0,0xffffffff,0,0,0,0};
    memcpy(flash+0x540000,arm,sizeof(arm));
    Fp2RadarMailbox mailbox={0};Fp2RadarHostLink host={0};
    fp2_mss_capture_set_generation(1);
    for(unsigned i=0;i<32;++i)fp2_mss_capture_poll(&mailbox,&host,i,false);
    fp2_mss_capture_measurement();
    Fp2RadarCaptureHeader h={.magic=FP2_CAPTURE_MAGIC,.version=1,.header_bytes=512,
        .record_bytes=FP2_CAPTURE_RECORD_BYTES,.frame_number=100,.reason=FP2_CAPTURE_IDLE,
        .cube_bytes=FP2_CAPTURE_CUBE_BYTES,.history_bytes=FP2_CAPTURE_HISTORY_BYTES,
        .conditioned_bytes=FP2_CAPTURE_CONDITIONED_BYTES,.points_bytes=FP2_CAPTURE_POINTS_BYTES,
        .ranges=212,.loops=72,.antennas=12,.history_frames=8,.waveform=1,
        .flags=FP2_CAPTURE_BLOCKING_RAW};
    uint32_t timing[]={FP2_CAPTURE_TIMING_MAGIC,100,46,0};
    memcpy(h.reserved+40,timing,sizeof(timing));memcpy(dss_l2,&h,sizeof(h));
    fp2_mss_capture_begin_frame(10046);fp2_mss_capture_observe(0,10046);
    fp2_mss_capture_events(100,0);
    Fp2RadarCaptureRequest r={FP2_CAPTURE_MAGIC,0x7e0000,100,0x20000000};
    fp2_mss_capture_receive(&r);
    for(unsigned i=0;i<10000 && !capture.wait_gap;++i)
        fp2_mss_capture_poll(&mailbox,&host,10046+i,false);
    assert(capture.writing && capture.wait_gap);
    assert(flash[0x6a0000]==255 && sent.frame_number!=100);
    fp2_mss_capture_poll(&mailbox,&host,30000,false);
    assert(sent.frame_number==100 && capture.phase==CAP_IDLE);
    // Payload is durable before sources can be reused by acquisition.
    memset(dss_l3,0x5a,sizeof(dss_l3));
    h.frame_number=101;h.reason=0;timing[1]=20000;
    memcpy(h.reserved+40,timing,sizeof(timing));memcpy(dss_l2,&h,sizeof(h));
    fp2_mss_capture_begin_frame(30146);fp2_mss_capture_observe(0,30146);
    fp2_mss_capture_events(101,0);r.frame_number=101;fp2_mss_capture_receive(&r);
    for(unsigned i=0;i<100 && capture.writing;++i)
        fp2_mss_capture_poll(&mailbox,&host,30146,false);
    assert(!capture.writing && sent.frame_number==101 && capture.counters[4]==1);
    Fp2RadarCaptureHeader saved;memcpy(&saved,flash+0x6a0000,sizeof(saved));
    uint32_t interval;memcpy(&interval,saved.reserved+52,4);
    assert(saved.flags&FP2_CAPTURE_BLOCKING_RAW);
    assert(interval==20100 && saved.frame_number==100);
    const uint32_t crc=saved.header_crc32;saved.header_crc32=0;
    assert(crc==~fp2_capture_crc32(UINT32_MAX,&saved,sizeof(saved)));
    assert(saved.payload_crc32==~fp2_capture_crc32(UINT32_MAX,flash+0x6a0200,FP2_CAPTURE_PAYLOAD_BYTES));
    puts("Blocking raw releases source before resumed-frame gap/header commit: pass");
    return 0;
}
"""


class BlockingRawTests(unittest.TestCase):
    def test_payload_release_resumed_frame_and_marked_gap(self):
        with tempfile.TemporaryDirectory(prefix="blocking-raw-") as name:
            path = Path(name)
            source = path / "raw.c"
            source.write_text(RAW_FIXTURE)
            exe = path / "raw"
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-pedantic",
                    "-DFP2_RADAR_CAPTURE",
                    "-DFP2_RADAR_CAPTURE_RAW=1",
                    *FW.include_flags(),
                    "-I" + str(Path(__file__).parent),
                    "-I" + str(COMPONENT),
                    str(source),
                    str(FW / "radar_capture_store.c"),
                    str(ROOT / "loader/core/release.c"),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([exe], check=True)
