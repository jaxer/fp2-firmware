// Isolated adapter tests. UART, GPIO and clock are test ports, never hardware.
#include "fp2.h"
#include "wire_frame.h"
#include "hex.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <cassert>
#include <cmath>
#include <algorithm>
#include <cmath>
#include <iostream>
using namespace esphome;
struct ComponentFixture : fp2::FP2Component { using FP2Component::send_frame_; };
int main() {
  uart::UARTComponent uart;
  binary_sensor::BinarySensor presence;
  sensor::Sensor count;
  text_sensor::TextSensor configuration;
  ComponentFixture component;
  component.set_uart_parent(&uart);
  component.set_presence(&presence);
  component.set_target_count(&count);
  component.set_configuration_status(&configuration);
  component.set_enable_target_reports(true);
  component.set_enable_target_events(true);
  component.setup();
  assert(!presence.has_state());
  auto receive=[&](uint8_t op,std::initializer_list<uint8_t> payload) {
    uint8_t bytes[128];
    const auto n=fp2_wire_encode(bytes,sizeof(bytes),7,op,payload.begin(),payload.size());
    uart.rx.insert(uart.rx.end(),bytes,bytes+n);
    component.loop();
  };
  test_clock=1000;
  receive(5,{1,4,0,1});
  assert(presence.has_state() && presence.state && std::isnan(count.state));
  assert(uart.tx.empty());
  component.set_allow_tx(true);
  test_clock=1050; component.loop();
  component.set_allow_configuration(true);
  assert(component.configure_scalar(0x106,1));
  test_clock=1100;component.loop(); // Report-enable precedes the queued write.
  test_clock=1150;component.loop(); // Then report ACK.
  test_clock=1200;component.loop();
  assert(component.configuration_state()==fp2::FP2Component::ConfigurationState::SENT);
  receive(3,{1,6,0,0});
  assert(component.configuration_state()==fp2::FP2Component::ConfigurationState::ACKNOWLEDGED);
  test_clock=1250;receive(5,{1,0x17,6,0,1,0});
  assert(component.targets_known());
  test_clock=1300;receive(5,{1,4,0,0});
  assert(!presence.state && count.state==0);
  const uint8_t forbidden[]={1,0x27,4,1};
  assert(!component.send_frame_(0,2,forbidden,sizeof(forbidden)));
  assert(!component.read_configuration(0x114,31));
  test_clock=100000;component.loop();
  assert(!presence.has_state());
#ifdef USE_FP2_RADAR_RECOVERY
  // Link and exercise the post-confirmation health action used by the bench.
  uart::UARTComponent health_uart;
  ComponentFixture health;
  health.set_uart_parent(&health_uart);
  health.setup();
  const size_t scene_start = health_uart.tx.size();
  assert(!health.request_radar_scene(-2));
  assert(!health.request_radar_scene(10));
  health.set_allow_tx(false);
  assert(!health.request_radar_scene(8));
  assert(health_uart.tx.size() == scene_start);
  health.set_allow_tx(true);
  for (int scene : {-1, 3, 8, 9}) {
    const size_t start = health_uart.tx.size();
    assert(health.request_radar_scene(scene));
    const auto *wire = health_uart.tx.data() + start;
    assert(wire[4] == (scene < 0 ? FP2_WIRE_QUERY : FP2_WIRE_WRITE));
    assert(wire[FP2_WIRE_HEADER_SIZE] == 1 && wire[FP2_WIRE_HEADER_SIZE+1] == 0x16);
    assert(health_uart.tx.size()-start == FP2_WIRE_FRAME_OVERHEAD+(scene < 0 ? 2 : 4));
    if (scene >= 0) assert(wire[FP2_WIRE_HEADER_SIZE+3] == scene);
  }
  health_uart.tx.resize(scene_start);
  const size_t status_start = health_uart.tx.size();
  assert(!health.request_radar_release_status(0, 123));
  assert(!health.request_radar_release_status(7, 0));
  health.set_allow_tx(false);
  assert(!health.request_radar_release_status(7, 123));
  assert(health_uart.tx.size() == status_start);
  health.set_allow_tx(true);
  assert(health.request_radar_release_status(7, 123));
  const size_t status_bytes = FP2_WIRE_FRAME_OVERHEAD + FP2_RELEASE_PAYLOAD;
  assert(health_uart.tx.size() == status_start + status_bytes);
  const uint8_t *status = health_uart.tx.data() + status_start;
  assert(status[4] == FP2_RELEASE_WRITE);
  assert(status[7] == fp2_wire_header_checksum(status));
  assert(fp2_wire_crc16(status, status_bytes - 2) ==
         (status[status_bytes - 2] | (uint16_t(status[status_bytes - 1]) << 8)));
  Fp2ReleaseMessage request{};
  assert(fp2_release_decode(&request, status + FP2_WIRE_HEADER_SIZE, FP2_RELEASE_PAYLOAD));
  assert(request.command == FP2_RELEASE_STATUS && request.challenge == 123 &&
         request.generation == 7 && request.frames == 0);
  health_uart.tx.resize(status_start);
  auto matching_logs=[](const char *needle) {
    return std::count_if(test_log_messages.begin(),test_log_messages.end(),
        [&](const std::string &text) { return text.find(needle)!=std::string::npos; });
  };
#ifdef USE_FP2_SLEEP_VITALS
  sensor::Sensor heart, breath, heart_conf;
  text_sensor::TextSensor heart_status;
  health.set_sleep_enabled(true);
  health.set_sleep_sensor(0,&heart);health.set_sleep_sensor(1,&breath);health.set_sleep_sensor(2,&heart_conf);
  health.set_sleep_hr_status(&heart_status);
  auto vital=[&](uint8_t confidence) {
    const uint8_t payload[]={1,0x59,6,0,12,19,0,0,70,0,confidence,15,0,100,6,5,2};
    uint8_t wire[64];const size_t count=fp2_wire_encode(wire,sizeof(wire),7,5,payload,sizeof(payload));
    health_uart.rx.insert(health_uart.rx.end(),wire,wire+count);health.loop();
  };
  vital(0);assert(std::isnan(heart.state) && breath.state==15 && heart_conf.state==0);
  assert(heart_status.state=="withheld");
  vital(50);assert(std::isnan(heart.state));
  vital(100);assert(heart.state==70 && heart_status.state=="reported");
  assert(matching_logs("Sleep packet: seq=7 generation=0")==3);
  for (uint8_t event : {1,2}) {
    const uint8_t event_payload[]={1,0x76,0,event};
    uint8_t event_wire[32];
    const size_t event_size=fp2_wire_encode(event_wire,sizeof(event_wire),8,5,event_payload,sizeof(event_payload));
    health_uart.rx.insert(health_uart.rx.end(),event_wire,event_wire+event_size);health.loop();
  }
  assert(matching_logs("Radar mode report: id=0176 type=00 value=1")==1);
  assert(matching_logs("Radar mode report: id=0176 type=00 value=2")==1);
  test_clock+=20001;health.loop();assert(std::isnan(heart.state) && std::isnan(breath.state));
  assert(heart_status.state=="stale");
  const size_t before_desk=health_uart.tx.size();
  assert(!health.request_sleep_setting(FP2_ATTR_SLEEP_ZONE_SIZE));
  assert(!health.configure_sleep_desk(2));
  assert(health_uart.tx.size()==before_desk);
  assert(health.configure_sleep_desk(1));
  assert(health.request_sleep_setting(FP2_ATTR_SLEEP_ZONE_SIZE));
  assert(!health.request_sleep_setting(FP2_ATTR_BACKGROUND_LEARNING));
  assert(health.configure_sleep_desk(0));
#endif
  std::vector<uint8_t> target_payload(62, 0);
  target_payload[0]=1; target_payload[1]=0x17; target_payload[2]=6;
  target_payload[4]=57; target_payload[5]=4;
  uint8_t target_wire[128];
  const size_t target_bytes=fp2_wire_encode(target_wire,sizeof(target_wire),7,5,target_payload.data(),target_payload.size());
  health_uart.rx.insert(health_uart.rx.end(),target_wire,target_wire+target_bytes);
  health.loop();
  assert(matching_logs("Radar mode targets: sequence=7 offset=0 size=62 data=")==1);
  assert(matching_logs("Radar mode targets: sequence=7 offset=48 size=62 data=")==1);
  assert(component.hold_radar_reset(true));
  assert(component.hold_radar_reset(false));
  assert(component.reset_radar());
  assert(matching_logs("origin=hold hold=1 uptime_ms=")==1);
  assert(matching_logs("origin=hold hold=0 uptime_ms=")==1);
  assert(matching_logs("origin=explicit uptime_ms=")==1);
  assert(matching_logs("Radar reset pulse begin:")==1);
  assert(matching_logs("Radar reset pulse complete:")==1);
  assert(!component.upload_radar_release("x0"));
  assert(component.open_radar_recovery(1000001));
  const size_t recovery_bytes = uart.tx.size();
  assert(!component.request_radar_release_status(7, 123));
  assert(uart.tx.size() == recovery_bytes);
  assert(matching_logs("Radar reset pulse begin:")==1);
  assert(!component.reset_radar()); // Rejected while probing: no false provenance.
  assert(matching_logs("origin=explicit uptime_ms=")==1);
  test_clock+=50;component.loop();
  test_clock+=16000;component.loop();
#endif
  component.dump_config();
  std::string tx(uart.tx.size()*2,'\0');
  fp2_wire::encode_hex(uart.tx.data(),uart.tx.size(),tx.data());
  std::cout<<configuration.state<<'\n'<<tx<<'\n';
}
