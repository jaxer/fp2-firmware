"""Run the ESP32's actual trial state machine in an isolated host process model.

This shares the protocol and its 30-second deadline; it is not an RF, bus or
cycle-accurate emulator. A passing model cannot establish undocumented MMIO
behaviour. The ARM replay separately rejects reserved device register accesses.
"""

import ctypes
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BRIDGE = r"""
#include "radar_trial.h"
#include "normal_commands.h"
#include "targets.h"
#include "hex.h"
#include <cstdio>
#include <cstring>
using fp2_wire::RadarTrial;
static unsigned diagnostic_lines;
static char diagnostic_line[256];
static void capture_log(unsigned sequence,unsigned offset,unsigned size,const char *data) {
 ++diagnostic_lines;
 std::snprintf(diagnostic_line,sizeof(diagnostic_line),
     "Radar mode targets: sequence=%u offset=%u size=%u data=%s",sequence,offset,size,data);
}
#define ESP_LOGI(tag,format,sequence,offset,size,data) capture_log(sequence,offset,size,data)
static void log_mode_frame(const fp2_wire::Frame &frame) {
// EXISTING_MODE_LOGGER
}
#undef ESP_LOGI
extern "C" {
void *create_trial(unsigned generation,unsigned previous) {
 auto *p=new RadarTrial;
 if(!p->start(generation,previous,0x3780c2fe,0,true)){delete p;return nullptr;}
 Fp2ReleaseMessage request{};
 p->advance(0,true,request); // Installed candidate: reset into WATCHING.
 return p;
}
void destroy_trial(void *p){delete static_cast<RadarTrial*>(p);}
int advance_trial(void *p,unsigned now,unsigned char *out) {
 Fp2ReleaseMessage request{};
 auto a=static_cast<RadarTrial*>(p)->advance(now,true,request);
 if(a==RadarTrial::Action::SEND)fp2_release_encode(out,request);
 return static_cast<int>(a);
}
void observe_trial(void *p,unsigned now,const unsigned char *data,unsigned size) {
 Fp2ReleaseMessage reply{};
 if(fp2_release_decode(&reply,data,size))static_cast<RadarTrial*>(p)->observe(reply,now);
}
int state_trial(void *p){return static_cast<int>(static_cast<RadarTrial*>(p)->state());}
unsigned desk_packet(unsigned sequence,unsigned attribute,unsigned char *out,unsigned capacity) {
 fp2_wire::Frame frame;
 if(!fp2_commands::sleep_desk_setting(sequence,attribute,frame))return 0;
 return fp2_wire_encode(out,capacity,frame.sequence,frame.operation,frame.payload.data(),frame.payload.size());
}
unsigned diagnostic_log(const unsigned char *data,unsigned size,char *out,unsigned capacity) {
 fp2_wire::Parser parser;fp2_wire::Frame frame;
 diagnostic_lines=0;
 for(unsigned i=0;i<size;++i)if(parser.feed(data[i],frame))log_mode_frame(frame);
 if(diagnostic_lines!=1)return 0;
 const unsigned length=std::strlen(diagnostic_line);
 if(length>=capacity)return 0;
 std::memcpy(out,diagnostic_line,length);return length;
}
bool diagnostic_leaves_targets_unchanged(const unsigned char *data,unsigned size) {
 fp2_wire::Parser parser;fp2_wire::Frame frame;
 for(unsigned i=0;i<size;++i)if(parser.feed(data[i],frame)) {
  fp2_wire::TargetSnapshot snapshot;snapshot.sequence=0xa5;
  snapshot.targets.resize(1);snapshot.targets[0].slot=0x7b;
  return !fp2_wire::decode_targets(frame,snapshot) && snapshot.sequence==0xa5 &&
      snapshot.targets.size()==1 && snapshot.targets[0].slot==0x7b;
 }
 return false;
}
bool desk_ack(const unsigned char *data,unsigned size,unsigned attribute) {
 fp2_wire::Parser parser;fp2_wire::Frame frame;
 for(unsigned i=0;i<size;++i)if(parser.feed(data[i],frame)) {
  uint16_t id;uint8_t tag;uint32_t value;
  return frame.operation==FP2_WIRE_ACK && fp2_wire::decode_scalar(frame,id,tag,value) && id==attribute && value==0;
 }
 return false;
}
}
"""


class Trial:
    """Native RadarTrial with actual wire payloads, bounded by caller clock."""

    SEND, RESET = 1, 2
    CONFIRMED, CHECKING_ROLLBACK = 6, 5

    def __init__(self, generation=8, previous=7):
        self.work = tempfile.TemporaryDirectory(prefix="fp2-trial-")
        directory = Path(self.work.name)
        # Compile the actual installed logger's envelope predicate and hex
        # loop too: a handcrafted log line could hide a wrong attribute ID.
        source = (ROOT / "esp32/components/fp2/fp2_release.cpp").read_text()
        logger = source[
            source.index("    const auto &p = frame.payload;") : source.index(
                "    // Bench programs report progress"
            )
        ]
        bridge = directory / "bridge.cpp"
        bridge.write_text(BRIDGE.replace("// EXISTING_MODE_LOGGER", logger))
        library = directory / "trial.so"
        subprocess.run(
            [
                os.environ.get("CXX", "c++"),
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-shared",
                "-fPIC",
                "-O2",
                "-I" + str(ROOT / "esp32/components/fp2"),
                "-I" + str(ROOT / "contracts/release"),
                "-I" + str(ROOT / "contracts/radar_host"),
                str(bridge),
                *[
                    str(ROOT / "esp32/components/fp2" / name)
                    for name in (
                        "radar_trial.cpp",
                        "normal_commands.cpp",
                        "protocol.cpp",
                        "targets.cpp",
                    )
                ],
                "-o",
                str(library),
            ],
            check=True,
            timeout=30,
        )
        self.lib = lib = ctypes.CDLL(str(library))
        lib.create_trial.argtypes = [ctypes.c_uint, ctypes.c_uint]
        lib.create_trial.restype = ctypes.c_void_p
        lib.destroy_trial.argtypes = [ctypes.c_void_p]
        lib.advance_trial.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_void_p]
        lib.observe_trial.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint,
            ctypes.c_void_p,
            ctypes.c_uint,
        ]
        lib.state_trial.argtypes = [ctypes.c_void_p]
        lib.desk_packet.argtypes = [
            ctypes.c_uint,
            ctypes.c_uint,
            ctypes.c_void_p,
            ctypes.c_uint,
        ]
        lib.desk_packet.restype = ctypes.c_uint
        lib.desk_ack.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint]
        lib.desk_ack.restype = ctypes.c_bool
        lib.diagnostic_leaves_targets_unchanged.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint,
        ]
        lib.diagnostic_leaves_targets_unchanged.restype = ctypes.c_bool
        lib.diagnostic_log.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint,
            ctypes.c_void_p,
            ctypes.c_uint,
        ]
        lib.diagnostic_log.restype = ctypes.c_uint
        self.handle = lib.create_trial(generation, previous)
        if not self.handle:
            raise ValueError("invalid trial generation pair")
        self.requests = []
        self.responses = []

    def advance(self, now):
        payload = ctypes.create_string_buffer(19)
        action = self.lib.advance_trial(self.handle, now, payload)
        if action == self.SEND:
            data = payload.raw
            self.requests.append((now, data))
            return action, data
        return action, None

    def observe(self, now, payload):
        data = ctypes.create_string_buffer(payload)
        self.lib.observe_trial(self.handle, now, data, len(payload))
        self.responses.append((now, payload))

    @property
    def state(self):
        return self.lib.state_trial(self.handle)

    def desk_packet(self, sequence, attribute):
        out = ctypes.create_string_buffer(64)
        count = self.lib.desk_packet(sequence, attribute, out, len(out))
        if not count:
            raise ValueError("unsupported desk packet")
        return out.raw[:count]

    def desk_ack(self, packet, attribute):
        return bool(
            self.lib.desk_ack(
                ctypes.create_string_buffer(packet), len(packet), attribute
            )
        )

    def diagnostic_log(self, packet):
        out = ctypes.create_string_buffer(256)
        size = self.lib.diagnostic_log(
            ctypes.create_string_buffer(packet), len(packet), out, len(out)
        )
        if not size:
            raise ValueError(
                "installed ESP32 logger did not emit exactly one bounded record"
            )
        return out.raw[:size].decode("ascii")

    def diagnostic_leaves_targets_unchanged(self, packet):
        return bool(
            self.lib.diagnostic_leaves_targets_unchanged(
                ctypes.create_string_buffer(packet), len(packet)
            )
        )

    def close(self):
        if self.handle:
            self.lib.destroy_trial(self.handle)
            self.handle = None
        self.work.cleanup()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
