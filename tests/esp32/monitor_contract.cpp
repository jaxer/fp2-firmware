// Standalone codec client: intentionally no ESP32 include path or Frame type.
#include "monitor_protocol.h"
#include <cassert>
#include <vector>
struct Packet { uint8_t sequence, operation; std::vector<uint8_t> payload; };
int main() {
  using namespace fp2_wire::monitor_protocol;
  const auto request=read_request<Packet>(7,0x08001000,2);
  assert(request.sequence==7 && request.operation==1);
  assert(request.payload==std::vector<uint8_t>({1,2,'F','P','2','M',1,8,0,0x10,0,2}));
  Packet reply{99,4,{1,2,5,0,10,3,'M',0,8,0,0x10,0,2,0xaa,0xbb}};
  const uint8_t *data=nullptr;
  assert(read_reply(reply,0x08001000,2,data)==Reply::VALID);
  assert(data==reply.payload.data()+13 && data[0]==0xaa && data[1]==0xbb);
  auto rejected=[&](Packet frame,Reply expected) {
    const uint8_t sentinel=0; const uint8_t *out=&sentinel;
    assert(read_reply(frame,0x08001000,2,out)==expected && out==&sentinel);
  };
  auto bad=reply; bad.operation=5; rejected(bad,Reply::UNRELATED);
  bad=reply; bad.payload[0]=2; rejected(bad,Reply::UNRELATED);
  bad=reply; bad.payload[11]=4; rejected(bad,Reply::UNRELATED);
  bad=reply; bad.payload.resize(12); rejected(bad,Reply::UNRELATED);
  bad=reply; bad.payload[4]=9; rejected(bad,Reply::INVALID);
  bad=reply; bad.payload[7]=1; rejected(bad,Reply::INVALID);
  bad=reply; bad.payload[12]=3; rejected(bad,Reply::INVALID);
  assert(tcmb_object(0x0802fff0,16) && !tcmb_object(0x0802fff0,17));
  assert(tcmb_object(0x08030000,0) && !tcmb_object(0x08030000,4));
  assert(!tcmb_object(0x08000001,4) && !tcmb_object(0x07fffffc,4));
  assert(!tcmb_object(0x08000000,UINT32_MAX));
}
