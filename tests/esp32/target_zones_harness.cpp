
#include "target_zones.h"
#include <cassert>
#include <iostream>
#include <string>
using namespace fp2_wire;
void boundary_tests(Frame original) {
  TargetZones m; std::array<uint8_t,40> grid{};assert(!m.snapshot_known());
  for (size_t row=0;row<20;++row)grid[2*row]=255;
  assert(!m.configure(0,grid) && !m.configure(31,grid));
  assert(m.configure(30,grid)); assert(!m.zone(30).known && !m.zone(1).known);
  assert(!m.zone(0).known && !m.zone(255).known);
  // All local mutations below are isolated unit inputs, never transmitted.
  Frame f=original; f.operation=5; f.payload.resize(20);
  f.payload[0]=1;f.payload[1]=0x17;f.payload[2]=6;
  f.payload[3]=0;f.payload[4]=15;f.payload[5]=1;
  auto point=[&](int a,int b,uint8_t flag) {
    f.payload[7]=(a>>8)&255;f.payload[8]=a&255;
    f.payload[9]=(b>>8)&255;f.payload[10]=b&255;f.payload[17]=flag;
  };
  point(100,100,0); assert(m.ingest(f,10));
  assert(m.zone(30).known && m.zone(30).occupied);
  assert(m.snapshot_known()&&m.latest_snapshot().targets.size()==1);
  assert(m.latest_snapshot().targets[0].x_cm==100);
  {
    // Named fields: slot 3, velocity (-100, 258) cm/s, SNR 0x0304, posture sitting, zone 7.
    Frame named=f; auto &q=named.payload;
    q[6]=3;q[11]=0xff;q[12]=0x9c;q[13]=1;q[14]=2;q[15]=3;q[16]=4;q[18]=1;q[19]=7;
    TargetSnapshot s; assert(decode_targets(named,s));
    const auto &t=s.targets[0];
    assert(t.slot==3&&t.x_cm==100&&t.y_cm==100&&t.vx_cm_s==-100);
    assert(t.vy_cm_s==0x0102&&t.snr_raw==0x0304&&t.status==0);
    assert(t.posture==uint8_t(Posture::SITTING)&&t.zone==7);
    assert(std::string(posture_name(1))=="sitting");
    assert(std::string(posture_name(2))=="standing");
    assert(std::string(posture_name(255))=="none");
    assert(posture_name(0)==nullptr&&posture_name(3)==nullptr);
    // One track sitting in zone 7: the zone sits, its neighbours have no posture.
    assert(posture_in_zone(s,7)==Posture::SITTING&&posture_in_zone(s,6)==Posture::NONE);
    // It stands up; a track with abnormal status is not classified.
    q[18]=2; assert(decode_targets(named,s)); assert(posture_in_zone(s,7)==Posture::STANDING);
    q[17]=1; assert(decode_targets(named,s)); assert(posture_in_zone(s,7)==Posture::NONE);
    // Outside every zone, and with nobody tracked, no zone has a posture.
    q[17]=0;q[19]=0; assert(decode_targets(named,s));
    for (unsigned z=0;z<=31;++z) assert(posture_in_zone(s,uint8_t(z))==Posture::NONE);
    assert(posture_in_zone(TargetSnapshot{},7)==Posture::NONE);
    // Two people in zone 7, one sitting and one standing: standing wins, in either order.
    for (unsigned first:{1u,2u}) {
      Frame two=named; auto &w=two.payload; w.resize(34);w[4]=29;w[5]=2;
      for (int i=0;i<14;++i) w[20+i]=w[6+i];
      w[19]=7;w[33]=7;w[18]=uint8_t(first);w[32]=uint8_t(3-first);
      assert(decode_targets(two,s)); assert(posture_in_zone(s,7)==Posture::STANDING);
    }
  }
  point(0,100,0); assert(m.ingest(f,20));assert(!m.zone(30).known);
  point(100,100,255); assert(m.ingest(f,30));assert(!m.zone(30).known);
  point(-100,100,255); assert(m.ingest(f,40));
  assert(m.zone(30).known && !m.zone(30).occupied);
  point(100,100,1);assert(m.ingest(f,50));assert(m.zone(30).known && !m.zone(30).occupied);
  point(400,100,0);assert(m.ingest(f,60));assert(!m.zone(30).known);
  point(100,0,0);assert(m.ingest(f,70));assert(!m.zone(30).known);
  point(100,-10,0);assert(m.ingest(f,80));assert(m.zone(30).known && !m.zone(30).occupied);
  point(100,100,0);assert(m.ingest(f,90));
  Frame good=f;
  for (unsigned op:{1u,2u,3u,4u,6u}) {f=good;f.operation=op;assert(!m.ingest(f,100));}
  for (unsigned tag:{0u,1u,2u,3u,4u,5u,7u}) {f=good;f.payload[2]=tag;assert(!m.ingest(f,100));}
  f=good;f.payload[4]++;assert(!m.ingest(f,100));
  f=good;f.payload.pop_back();assert(!m.ingest(f,100));
  f=good;f.payload.push_back(0);assert(!m.ingest(f,100));
  assert(m.zone(30).updated_ms==90 && m.zone(30).occupied);
  assert(m.snapshot_known()&&m.latest_snapshot().targets[0].x_cm==100);
  // Explicit32target MVPbound, with no out-of-bounds access.
  f=good;f.payload.resize(6+14*32,0);f.payload[3]=1;f.payload[4]=193;f.payload[5]=32;
  assert(m.ingest(f,110));
  f.payload.resize(6+14*33,0);f.payload[3]=1;f.payload[4]=207;f.payload[5]=33;
  assert(!m.ingest(f,120));assert(m.zone(30).updated_ms==110&&!m.zone(30).known);
  assert(m.snapshot_known()&&m.latest_snapshot().targets.size()==33);
  // Definite eligible target overrides a separate ambiguous candidate.
  f=good;f.payload.insert(f.payload.end(),good.payload.begin()+6,good.payload.end());
  f.payload[4]=29;f.payload[5]=2;f.payload[17]=255;
  assert(m.ingest(f,130));assert(m.zone(30).known && m.zone(30).occupied);
  // Explicit roomempty clears only configuredzone; roomoccupied never fills it.
  f=good;f.operation=4;f.payload={1,4,0,0};assert(m.ingest(f,140));
  assert(m.zone(30).known && !m.zone(30).occupied && m.zone(30).updated_ms==140);
  assert(!m.snapshot_known()&&m.latest_snapshot().targets.size()==2);
  f.payload[3]=1;assert(m.ingest(f,150));assert(m.zone(30).updated_ms==140);
  f.payload[3]=2;assert(!m.ingest(f,160));
  assert(m.ingest(good,170)&&m.snapshot_known());
  m.invalidate();assert(!m.zone(30).known&&!m.snapshot_known());
  assert(m.latest_snapshot().targets.size()==1);
  assert(m.configure(30,grid));assert(!m.zone(30).known);
}
int main() {
  TargetZones model; std::array<uint8_t,40>a{},b{};
  for(size_t r=0;r<20;++r){a[2*r]=255;b[2*r+1]=255;}
  assert(model.configure(1,a) && model.configure(2,b));
  Parser parser;Frame frame;char byte;uint32_t now=0;bool checked=false;
  while(std::cin.get(byte)) {
    if(!parser.feed(static_cast<uint8_t>(byte),frame))continue;
    if(!checked){boundary_tests(frame);checked=true;}
    assert(model.ingest(frame,++now));
    const auto &x=model.zone(1);const auto &y=model.zone(2);
    std::cout<<x.known<<" "<<x.occupied<<" "<<y.known<<" "<<y.occupied<<"\n";
  }
  assert(checked);
}
