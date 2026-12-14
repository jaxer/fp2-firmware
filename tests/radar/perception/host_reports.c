#include "host_link.h"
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
int main(void) {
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
