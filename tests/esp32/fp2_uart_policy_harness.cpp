#include "uart_policy.h"
#include "hex.h"
#include <array>
#include <cassert>
#include <cstdint>
#include <random>
#include <string>

// Differential reference is the original normal-frame allowlist, before the split.
static bool previous(uint8_t op,const uint8_t *p,size_t n,bool targets,bool orientation) {
  return (op==1 && n==2 && p[0]==1 && p[1]==4) ||
    (op==3 && n==4 && p[2]==0 && p[3]==0) ||
    (targets && op==2 && n==4 && p[0]==1 && p[1]==0x12 && p[2]==4 && p[3]==1) ||
    (orientation && (op==4 || op==5) && ((n==5 && p[0]==1 && p[1]==0x20 && p[2]==1) ||
                                      (n==4 && p[0]==1 && p[1]==0x43 && p[2]==0)));
}
int main() {
  std::mt19937 random(6843);
  std::array<uint8_t,56> payload{};
  for(unsigned test=0;test<10000;++test) {
    for(auto &byte:payload)byte=static_cast<uint8_t>(random());
    const auto size=random()%57,op=random()%256;
    for(bool targets:{false,true})for(bool orientation:{false,true})
      assert(fp2_wire::normal_tx_allowed(op,payload.data(),size,targets,orientation)==
             previous(op,payload.data(),size,targets,orientation));
  }
  const uint8_t health[]={1,4},enable[]={1,0x12,4,1},angle[]={1,0x20,1,0,43},direction[]={1,0x43,0,7};
  assert(fp2_wire::normal_tx_allowed(1,health,2,false,false));
  assert(!fp2_wire::normal_tx_allowed(2,enable,4,false,false));
  assert(fp2_wire::normal_tx_allowed(2,enable,4,true,false));
  assert(fp2_wire::normal_tx_allowed(4,angle,5,false,true));
  assert(fp2_wire::normal_tx_allowed(5,direction,4,false,true));
  assert(!fp2_wire::normal_tx_allowed(2,direction,4,false,true));
  // The posture enable (0157 = true) is allowed only when posture reports are on.
  const uint8_t posture[]={1,0x57,4,1},posture_off[]={1,0x57,4,0};
  assert(!fp2_wire::normal_tx_allowed(2,posture,4,true,true));
  assert(!fp2_wire::normal_tx_allowed(2,posture,4,true,true,false));
  assert(fp2_wire::normal_tx_allowed(2,posture,4,false,false,true));
  assert(!fp2_wire::normal_tx_allowed(2,posture_off,4,true,true,true));
  assert(!fp2_wire::normal_tx_allowed(4,posture,4,true,true,true));
  assert(!fp2_wire::normal_tx_allowed(2,enable,4,false,false,true));
  for(unsigned byte=0;byte<256;++byte) {
    char text[2];uint8_t value=byte;fp2_wire::encode_hex(&value,1,text);
    assert((fp2_wire::hex_nibble(text[0])*16+fp2_wire::hex_nibble(text[1]))==int(byte));
  }
  assert(fp2_wire::hex_nibble('A')==10 && fp2_wire::hex_nibble('G')==-1);
}
