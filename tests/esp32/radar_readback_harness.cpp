// Synthetic isolated fixtures only; no device, captured configuration or live service.
#include "radar_readback.h"
#include <cassert>
#include <iostream>
#include <vector>
using namespace fp2_wire;
using Result = ConfigurationReader::Result;

namespace {
Frame ok_response() {
  std::vector<uint8_t> p(FP2_READBACK_RESPONSE_SIZE, 0);
  fp2_readback_response_header(p.data(), FP2_READBACK_ALL, FP2_READBACK_OK);
  uint8_t *data = p.data() + FP2_READBACK_HEADER_SIZE;
  // Zone 1: active, sensitivity 2, type 3, close-away suppressed, mask 0x10..
  uint8_t *z1 = data + FP2_READBACK_ZONES_OFFSET;
  z1[0] = 1, z1[1] = 2, z1[2] = 3, z1[3] = 1;
  for (int i = 0; i < 40; ++i) z1[4 + i] = uint8_t(0x10 + i);
  // Zone 30: active, mask 0xa0..
  uint8_t *z30 = data + FP2_READBACK_ZONES_OFFSET + 29 * FP2_READBACK_ZONE_BYTES;
  z30[0] = 1, z30[1] = 1, z30[2] = 4;
  for (int i = 0; i < 40; ++i) z30[4 + i] = uint8_t(0xa0 + i);
  // States: zone 1 occupied, zone 2 vacant, zone 3 not configured.
  data[FP2_READBACK_STATES_OFFSET + 0] = 2;
  data[FP2_READBACK_STATES_OFFSET + 1] = 1;
  // Scalars: expansion stored 1 (wire 2), sensitivity 2, orientation 0x01020304, mount 3.
  uint8_t *s = data + FP2_READBACK_SCALARS_OFFSET;
  s[3] = 1;
  s[7] = 2;
  s[8] = 1, s[9] = 2, s[10] = 3, s[11] = 4;
  s[15] = 3;
  for (int m = 0; m < 3; ++m)
    for (int i = 0; i < 40; ++i) data[FP2_READBACK_MAPS_OFFSET + 40 * m + i] = uint8_t(0x40 * (m + 1) + i);
  return Frame{9, FP2_WIRE_RESPONSE, p};
}

RadarReadback started(uint32_t now = 100) {
  RadarReadback r;
  assert(r.start(now));
  Frame req;
  assert(r.next_request(now, 5, req));
  return r;
}
}  // namespace

int main() {
  // Request bytes, once per start.
  {
    RadarReadback r;
    Frame req;
    assert(!r.next_request(0, 1, req));
    assert(r.start(0) && !r.start(0) && r.busy());
    assert(r.next_request(10, 7, req));
    assert(req.sequence == 7 && req.operation == FP2_WIRE_QUERY);
    assert((req.payload == std::vector<uint8_t>{0xf2, 0x52, 0x06, 0x00, 0x01, 0x01}));
    assert(!r.next_request(11, 8, req) && r.busy());
    // Not complete: nothing readable yet.
    Result out;
    assert(!r.result(FP2_ATTR_ZONE_MASK, 1, out));
  }

  // Full OK response.
  {
    RadarReadback r = started();
    const Frame f = ok_response();
    assert(is_readback_response(f));
    assert(r.ingest(f, 150) && r.complete() && !r.failed() && !r.busy());
    assert(r.completed_at() == 150);
    Result out;
    assert(r.result(FP2_ATTR_ZONE_MASK, 1, out));
    assert(out.kind == ConfigurationReader::Kind::ZONE && out.zone_id == 1);
    assert(out.active_byte == 1 && out.sensitivity == 2 && out.type == 3 && out.close_away == 1);
    for (int i = 0; i < 40; ++i) assert(out.mask[i] == 0x10 + i);
    assert(r.result(FP2_ATTR_ZONE_MASK, 30, out));
    assert(out.zone_id == 30 && out.active_byte == 1 && out.type == 4 && out.close_away == 0);
    for (int i = 0; i < 40; ++i) assert(out.mask[i] == 0xa0 + i);
    assert(r.result(FP2_ATTR_ZONE_MASK, 2, out) && out.active_byte == 0);
    assert(!r.result(FP2_ATTR_ZONE_MASK, 0, out) && !r.result(FP2_ATTR_ZONE_MASK, 31, out));

    // Privacy expansion wire value = 3 - raw.
    assert(r.result(FP2_ATTR_PRIVACY_EXPANSION, 0, out));
    assert(out.kind == ConfigurationReader::Kind::SCALAR && out.raw_value == 1 && out.wire_value == 2);
    assert(r.result(FP2_ATTR_DETECTION_SENSITIVITY, 0, out) && out.raw_value == 2 && out.wire_value == 2);
    assert(r.result(FP2_ATTR_INSTALLATION_ORIENTATION, 0, out) && out.raw_value == 0x01020304 &&
           out.wire_value == 0x01020304);
    assert(r.result(FP2_ATTR_ROOM_PLACEMENT, 0, out) && out.raw_value == 3 && out.wire_value == 3);
    assert(!r.result(FP2_ATTR_PRIVACY_EXPANSION, 1, out));

    const uint16_t maps[] = FP2_READBACK_MAP_ATTRIBUTES;
    for (int m = 0; m < 3; ++m) {
      assert(r.result(maps[m], 0, out) && out.kind == ConfigurationReader::Kind::SPECIAL_MAP);
      for (int i = 0; i < 40; ++i) assert(out.mask[i] == uint8_t(0x40 * (m + 1) + i));
    }
    assert(!r.result(0x7777, 0, out));

    // Zone states: 0 not known, 1 known vacant, 2 occupied.
    NativeSnapshot snap;
    r.zone_states(snap);
    assert(snap.zones[0].known && snap.zones[0].configured && snap.zones[0].occupied);
    assert(snap.zones[1].known && snap.zones[1].configured && !snap.zones[1].occupied);
    assert(!snap.zones[2].known && !snap.zones[2].configured && !snap.zones[2].occupied);
    assert(snap.zones[0].active_byte == 1 && snap.zones[29].active_byte == 1 && snap.zones[1].active_byte == 0);

    // A finished read can be restarted.
    assert(r.start(200) && r.busy() && !r.complete());
  }

  // UNSUPPORTED status and wrong lengths mark the read failed.
  {
    RadarReadback r = started();
    std::vector<uint8_t> p(FP2_READBACK_HEADER_SIZE);
    fp2_readback_response_header(p.data(), FP2_READBACK_ALL, FP2_READBACK_UNSUPPORTED);
    assert(r.ingest(Frame{9, FP2_WIRE_RESPONSE, p}, 110) && r.failed() && !r.complete());
  }
  for (int fault = 0; fault < 2; ++fault) {
    RadarReadback r = started();
    Frame f = ok_response();
    if (fault == 0) {
      f.payload.pop_back();
      f.payload[4] = uint8_t(f.payload[4] - 1);  // length field consistent, data short
    } else {
      f.payload.push_back(0);
      f.payload[4] = uint8_t(f.payload[4] + 1);
    }
    assert(r.ingest(f, 110) && r.failed() && !r.complete());
    Result out;
    assert(!r.result(FP2_ATTR_ZONE_MASK, 1, out));
  }
  {  // Declared length does not match the frame.
    RadarReadback r = started();
    Frame f = ok_response();
    f.payload[4] ^= 1;
    assert(r.ingest(f, 110) && r.failed());
  }

  // Timeout, including across counter rollover.
  {
    RadarReadback r = started(1000);
    assert(!r.expired(1000 + RadarReadback::TIMEOUT_MS - 1) && r.busy());
    assert(r.expired(1000 + RadarReadback::TIMEOUT_MS) && r.failed());
    RadarReadback w = started(UINT32_MAX - 10);
    assert(!w.expired(RadarReadback::TIMEOUT_MS - 12) && w.expired(RadarReadback::TIMEOUT_MS - 11));
    RadarReadback idle;
    assert(!idle.expired(100000));
    RadarReadback done = started();
    assert(done.ingest(ok_response(), 120) && !done.expired(100000) && done.complete());
  }

  // Unrelated frames are not consumed.
  {
    RadarReadback r = started();
    Frame other = ok_response();
    other.payload[1] = 0x53;
    assert(!is_readback_response(other) && !r.ingest(other, 110) && r.busy());
    Frame wrong_op = ok_response();
    wrong_op.operation = FP2_WIRE_REPORT;
    assert(!r.ingest(wrong_op, 110) && r.busy());
    Frame tiny{1, FP2_WIRE_RESPONSE, {0x01}};
    assert(!r.ingest(tiny, 110) && r.busy());
    // Not waiting: a read-back response is ignored.
    RadarReadback idle;
    assert(!idle.ingest(ok_response(), 110) && !idle.complete());
  }
  // Return-to-factory request and response round trip.
  {
    uint8_t req[FP2_RETIRE_REQUEST_SIZE], res[FP2_RETIRE_RESPONSE_SIZE];
    fp2_retire_request(req);
    assert(fp2_retire_is_request(req, sizeof(req)) && !fp2_retire_is_request(req, sizeof(req) - 1));
    req[8] = 'X';
    assert(!fp2_retire_is_request(req, sizeof(req)));
    for (uint8_t status : {uint8_t(FP2_RETIRE_DONE), uint8_t(FP2_RETIRE_REFUSED)}) {
      fp2_retire_response(res, status);
      assert(res[4] == 5 && fp2_retire_status(res, sizeof(res)) == status);
      assert(!fp2_retire_is_request(res, sizeof(res)));
    }
    assert(fp2_retire_status(res, sizeof(res) - 1) == -1);
    res[5] = 'X';
    assert(fp2_retire_status(res, sizeof(res)) == -1);
    fp2_retire_request(req);
    assert(fp2_retire_status(req, sizeof(req)) == -1);
  }
  std::cout << "radar readback checks passed\n";
}
