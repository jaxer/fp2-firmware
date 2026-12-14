// Golden wire fixtures emitted by the native rehearsal writer, not device data.
#include "sleep_vitals.h"
#include "normal_commands.h"
#include <cassert>
#include <string>
#include <iostream>
using fp2_wire::SleepVitals;
fp2_wire::Frame packet(const std::string &hex, uint8_t op=5) {
  fp2_wire::Frame frame{7,op,{}};
  for (size_t i=0;i<hex.size();i+=2)frame.payload.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i,2),nullptr,16)));
  return frame;
}
int main() {
  using V=SleepVitals::Validity;
  const auto placeholder=packet("015906000c0f00004600000f0000010301");
  const auto reported=packet("015906000c1300004600640f0064060502");
  SleepVitals s;
  assert(!s.ingest(reported,0));
  s.enable(true);
  assert(s.ingest(placeholder,0));
  assert(s.validity(true,0)==V::WITHHELD && s.validity(false,0)==V::WITHHELD);
  assert(s.packet().bytes[0]==15 && s.packet().bytes[3]==70);
  assert(s.ingest(reported,100));
  assert(s.validity(true,100)==V::REPORTED && s.validity(false,100)==V::REPORTED);
  assert(s.packet().bytes[0]==19 && s.packet().bytes[10]==5 && s.packet().bytes[11]==2);
  assert(s.packet().sequence==7 && s.packet().received_ms==100);
  auto harmonic=reported;harmonic.payload[10]=50;
  assert(s.ingest(harmonic,200));
  assert(s.validity(true,200)==V::WITHHELD && s.validity(false,200)==V::REPORTED);
  assert(s.ingest(packet("01610001"),210));
  assert(s.coarse_state()==1 && s.packet().bytes[11]==2); // Different state machines.
  assert(s.ingest(packet("01710000"),220) && s.in_bed());
  assert(s.ingest(packet("01710001"),230) && !s.in_bed());
  assert(s.validity(false,230)==V::ABSENT);
  assert(s.ingest(packet("01710000"),240));
  assert(s.ingest(packet("01670000"),250));
  assert(s.validity(false,250)==V::ABSENT);
  assert(!s.ingest(packet("01040001"),260)); // Room presence never becomes sleep presence.
  assert(s.ingest(packet("01670001"),270));
  assert(s.ingest(reported,300));
  assert(s.validity(true,20300)==V::REPORTED);
  assert(s.expire(20301) && s.validity(true,20301)==V::STALE);
  assert(!s.expire(20302));
  auto bad=reported;
  for (size_t n=0;n<reported.payload.size();++n) {
    bad=reported;bad.payload.resize(n);assert(!s.ingest(bad,30000));
  }
  bad=reported;bad.payload.push_back(0);assert(!s.ingest(bad,30000));
  bad=reported;bad.payload[2]=0;assert(!s.ingest(bad,30000));
  bad=reported;bad.payload[4]=11;assert(!s.ingest(bad,30000));
  bad=reported;bad.operation=4;assert(!s.ingest(bad,30000));
  s.scene(3);assert(s.validity(true,40000)==V::UNKNOWN);
  s.scene(9);s.generation(12);assert(s.validity(true,40000)==V::UNKNOWN);
  assert(s.ingest(reported,UINT32_MAX-1000));
  assert(s.validity(true,500)==V::REPORTED);
  s.generation(13);assert(s.validity(true,500)==V::UNKNOWN);
  auto absent=reported;absent.payload[8]=0;absent.payload[11]=0;absent.payload[16]=0;
  assert(s.ingest(absent,1000));assert(s.validity(true,1000)==V::ABSENT);
  assert(s.packet().bytes[1]==0 && s.packet().bytes[2]==0 && s.packet().bytes[4]==0 && s.packet().bytes[7]==0);
  fp2_wire::Frame fixed;
  assert(fp2_commands::sleep_desk_setting(3,FP2_ATTR_SLEEP_ZONE_SIZE,fixed));
  assert(fixed.payload==std::vector<uint8_t>({1,0x69,2,0,200,0,200}));
  assert(fp2_commands::sleep_desk_setting(3,FP2_ATTR_INSTALLATION_ANGLE,fixed));
  assert(fixed.payload==std::vector<uint8_t>({1,0x20,1,0,90}));
  for (auto id : {FP2_ATTR_SLEEP_ZONE_MOUNT,FP2_ATTR_ROOM_PLACEMENT,
                  FP2_ATTR_SENSOR_ORIENTATION,FP2_ATTR_INSTALLATION_ORIENTATION}) {
    assert(fp2_commands::sleep_desk_setting(3,id,fixed));
    assert(fixed.payload[2]==0 && fixed.payload[3]==0);
  }
  assert(fp2_commands::sleep_desk_setting(3,FP2_ATTR_TARGETS_ENABLED,fixed));
  assert(fixed.payload[2]==4 && fixed.payload[3]==1);
  const auto saved=fixed.payload;
  assert(!fp2_commands::sleep_desk_setting(256,FP2_ATTR_SLEEP_ZONE_SIZE,fixed));
  assert(!fp2_commands::sleep_desk_setting(3,FP2_ATTR_BACKGROUND_LEARNING,fixed));
  assert(!fp2_commands::sleep_desk_setting(3,FP2_ATTR_SLEEP_STATUS,fixed));
  assert(fixed.payload==saved);
  std::cout << "Sleep wire fixtures: strict frame/length/tag, withheld/absent/stale, state/bed polarity and clock wrap pass\n";
}
