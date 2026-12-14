#include "host_link.h"
#include "normal_attributes.h"
#include "radar_readback_wire.h"
#include <assert.h>
#include <string.h>
// Synthetic fixtures only: zones, scalars and masks written through the normal host frames.
typedef struct { size_t count; size_t size; uint8_t frame[FP2_WIRE_MAX_FRAME]; } Sink;
static void record(void *context, const uint8_t *frame, size_t size) {
    Sink *sink = context;
    assert(size <= sizeof(sink->frame));
    memcpy(sink->frame, frame, size);
    sink->size = size;
    ++sink->count;
}
static void send_frame(Fp2RadarHostLink *host, uint8_t operation, const uint8_t *payload, size_t size) {
    uint8_t frame[FP2_WIRE_MAX_FRAME];
    const size_t written = fp2_wire_encode(frame, sizeof(frame), 1, operation, payload, size);
    assert(written != 0);
    fp2_radar_host_feed(host, frame, written);
}
static void write_byte(Fp2RadarHostLink *host, uint16_t attribute, uint8_t value) {
    const uint8_t payload[] = {(uint8_t)(attribute >> 8), (uint8_t)attribute, FP2_VALUE_BYTE, value};
    send_frame(host, FP2_WIRE_WRITE, payload, sizeof(payload));
}
static void write_zone_property(Fp2RadarHostLink *host, uint16_t attribute, uint8_t zone, uint8_t value) {
    const uint8_t payload[] = {(uint8_t)(attribute >> 8), (uint8_t)attribute, FP2_VALUE_WORD, zone, value};
    send_frame(host, FP2_WIRE_WRITE, payload, sizeof(payload));
}
static void write_zone(Fp2RadarHostLink *host, uint8_t id, uint8_t fill) {
    uint8_t payload[6 + FP2_READBACK_MASK_BYTES] = {FP2_ATTR_ZONE_MASK >> 8, (uint8_t)FP2_ATTR_ZONE_MASK,
                                                    FP2_VALUE_OCTETS, 0, 1 + FP2_READBACK_MASK_BYTES, id};
    for (size_t i = 0; i < FP2_READBACK_MASK_BYTES; ++i) {
        payload[6 + i] = (uint8_t)(fill + i);
    }
    send_frame(host, FP2_WIRE_WRITE, payload, sizeof(payload));
}
static void write_mask(Fp2RadarHostLink *host, uint16_t attribute, uint8_t fill) {
    uint8_t payload[5 + FP2_READBACK_MASK_BYTES] = {(uint8_t)(attribute >> 8), (uint8_t)attribute,
                                                    FP2_VALUE_OCTETS, 0, FP2_READBACK_MASK_BYTES};
    for (size_t i = 0; i < FP2_READBACK_MASK_BYTES; ++i) {
        payload[5 + i] = (uint8_t)(fill + i);
    }
    send_frame(host, FP2_WIRE_WRITE, payload, sizeof(payload));
}
static unsigned retire_calls;
static bool retire_stub(void *context) { ++retire_calls; return *(bool *)context; }
static void check_retire(Sink *sink, Fp2RadarHostLink *host, uint8_t operation, const uint8_t *request,
                         int expected_status) {
    sink->count = 0;
    send_frame(host, operation, request, FP2_RETIRE_REQUEST_SIZE);
    if (expected_status < 0) {
        assert(sink->count == 0);
        return;
    }
    assert(sink->count == 1 && sink->frame[4] == FP2_WIRE_RESPONSE);
    const uint8_t expected[] = {0xf2, 0x53, 6, 0, 5, 'F', 'A', 'C', 'T', (uint8_t)expected_status};
    assert(sink->size == FP2_WIRE_FRAME_OVERHEAD + sizeof(expected));
    assert(memcmp(sink->frame + FP2_WIRE_HEADER_SIZE, expected, sizeof(expected)) == 0);
}
int main(void) {
    static Sink sink;
    static Fp2RadarHostLink host;
    fp2_radar_host_init(&host, FP2_READBACK_FIRST_VERSION, record, &sink);

    write_zone(&host, 3, 0x10);
    write_zone(&host, 7, 0x50);
    write_zone_property(&host, FP2_ATTR_ZONE_SENSITIVITY, 3, 2);
    write_zone_property(&host, FP2_ATTR_ZONE_TYPE, 3, 5);
    write_zone_property(&host, FP2_ATTR_ZONE_CLOSE_AWAY_ENABLED, 7, 0);
    write_byte(&host, FP2_ATTR_PRIVACY_EXPANSION, 1);
    write_byte(&host, FP2_ATTR_DETECTION_SENSITIVITY, 2);
    write_byte(&host, FP2_ATTR_INSTALLATION_ORIENTATION, 1);
    write_byte(&host, FP2_ATTR_ROOM_PLACEMENT, 3);
    write_mask(&host, FP2_ATTR_ROOM_MASK, 0x60);
    write_mask(&host, FP2_ATTR_TIMEOUT_MASK, 0x70);
    write_mask(&host, FP2_ATTR_INTERFERENCE_MASK, 0x80);
    assert(host.zone_count == 2);
    // Occupancy is driven by the tracker; set the live state directly.
    for (size_t i = 0; i < host.zone_count; ++i) {
        host.zones[i].occupied = host.zones[i].id == 7;
    }

    // Unrelated attribute, wrong operation and malformed request produce no response.
    sink.count = 0;
    const uint8_t request[] = {0xf2, 0x52, 6, 0, 1, FP2_READBACK_ALL};
    send_frame(&host, FP2_WIRE_WRITE, request, sizeof(request));
    const uint8_t bad[] = {0xf2, 0x52, 6, 0, 1, 2};
    send_frame(&host, FP2_WIRE_QUERY, bad, sizeof(bad));
    assert(sink.count == 0);

    send_frame(&host, FP2_WIRE_QUERY, request, sizeof(request));
    assert(sink.count == 1);
    assert(sink.size == FP2_WIRE_FRAME_OVERHEAD + FP2_READBACK_RESPONSE_SIZE);
    assert(sink.frame[4] == FP2_WIRE_RESPONSE);
    const uint8_t *payload = sink.frame + FP2_WIRE_HEADER_SIZE;
    const uint8_t header[] = {0xf2, 0x52, 6, (FP2_READBACK_DATA_SIZE + 2) >> 8,
                              (uint8_t)(FP2_READBACK_DATA_SIZE + 2), FP2_READBACK_ALL, FP2_READBACK_OK};
    assert(memcmp(payload, header, sizeof(header)) == 0);
    assert(fp2_readback_match(payload, FP2_READBACK_RESPONSE_SIZE, &(uint8_t){0}) == payload + FP2_READBACK_HEADER_SIZE);
    const uint8_t *data = payload + FP2_READBACK_HEADER_SIZE;

    // Zone records: byte 0 active, 1 sensitivity, 2 type, 3 close-away suppressed, then the raw mask.
    const uint8_t *zone3 = data + FP2_READBACK_ZONES_OFFSET + 2 * FP2_READBACK_ZONE_BYTES;
    assert(zone3[0] == 1 && zone3[1] == 2 && zone3[2] == 5 && zone3[3] == 0);
    for (size_t i = 0; i < FP2_READBACK_MASK_BYTES; ++i) assert(zone3[4 + i] == (uint8_t)(0x10 + i));
    const uint8_t *zone7 = data + FP2_READBACK_ZONES_OFFSET + 6 * FP2_READBACK_ZONE_BYTES;
    assert(zone7[0] == 1 && zone7[3] == 1);
    for (size_t i = 0; i < FP2_READBACK_MASK_BYTES; ++i) assert(zone7[4 + i] == (uint8_t)(0x50 + i));
    // Unconfigured zones are all zero except the close-away flag default, and have state 0.
    for (size_t id = 1; id <= FP2_READBACK_ZONES; ++id) {
        const uint8_t *zone = data + FP2_READBACK_ZONES_OFFSET + (id - 1) * FP2_READBACK_ZONE_BYTES;
        const uint8_t state = data[FP2_READBACK_STATES_OFFSET + id - 1];
        if (id == 3) assert(state == 1);
        else if (id == 7) assert(state == 2);
        else {
            assert(state == 0 && zone[0] == 0);
            for (size_t i = 4; i < FP2_READBACK_ZONE_BYTES; ++i) assert(zone[i] == 0);
        }
    }

    // Scalars: privacy expansion stored as 3 - written, big-endian words.
    const uint8_t *scalars = data + FP2_READBACK_SCALARS_OFFSET;
    const uint8_t expected[4][4] = {{0, 0, 0, 2}, {0, 0, 0, 2}, {0, 0, 0, 1}, {0, 0, 0, 3}};
    assert(memcmp(scalars, expected, sizeof(expected)) == 0);

    // Masks: room, timeout, interference.
    const uint8_t fills[FP2_READBACK_MAP_COUNT] = {0x60, 0x70, 0x80};
    for (size_t m = 0; m < FP2_READBACK_MAP_COUNT; ++m) {
        const uint8_t *mask = data + FP2_READBACK_MAPS_OFFSET + FP2_READBACK_MASK_BYTES * m;
        for (size_t i = 0; i < FP2_READBACK_MASK_BYTES; ++i) assert(mask[i] == (uint8_t)(fills[m] + i));
    }

    // Deleting a zone clears it from the next response.
    const uint8_t empty[6 + FP2_READBACK_MASK_BYTES] = {FP2_ATTR_ZONE_MASK >> 8, (uint8_t)FP2_ATTR_ZONE_MASK,
                                                        FP2_VALUE_OCTETS, 0, 1 + FP2_READBACK_MASK_BYTES, 3};
    send_frame(&host, FP2_WIRE_WRITE, empty, sizeof(empty));
    sink.count = 0;
    send_frame(&host, FP2_WIRE_QUERY, request, sizeof(request));
    data = sink.frame + FP2_WIRE_HEADER_SIZE + FP2_READBACK_HEADER_SIZE;
    assert(sink.count == 1 && data[FP2_READBACK_STATES_OFFSET + 2] == 0 &&
           data[FP2_READBACK_ZONES_OFFSET + 2 * FP2_READBACK_ZONE_BYTES] == 0);
    assert(data[FP2_READBACK_STATES_OFFSET + 6] == 2);

    // Return to factory: refused without a handler, done when the handler accepts.
    uint8_t retire[FP2_RETIRE_REQUEST_SIZE];
    fp2_retire_request(retire);
    assert(memcmp(retire, (uint8_t[]){0xf2, 0x53, 6, 0, 4, 'F', 'A', 'C', 'T'}, sizeof(retire)) == 0);
    host.retire_control = NULL;
    check_retire(&sink, &host, FP2_WIRE_WRITE, retire, FP2_RETIRE_REFUSED);
    bool accept = true;
    host.retire_control = retire_stub;
    host.retire_control_context = &accept;
    check_retire(&sink, &host, FP2_WIRE_WRITE, retire, FP2_RETIRE_DONE);
    assert(retire_calls == 1);
    accept = false;
    check_retire(&sink, &host, FP2_WIRE_WRITE, retire, FP2_RETIRE_REFUSED);
    assert(retire_calls == 2);
    accept = true;
    check_retire(&sink, &host, FP2_WIRE_QUERY, retire, -1);
    uint8_t wrong[FP2_RETIRE_REQUEST_SIZE];
    memcpy(wrong, retire, sizeof(wrong));
    wrong[8] = 'X';
    check_retire(&sink, &host, FP2_WIRE_WRITE, wrong, -1);
    assert(retire_calls == 2);
    return 0;
}
