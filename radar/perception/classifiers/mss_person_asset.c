#include "mss_person_asset.h"

#include <string.h>

enum {
    FACTORY_PACKAGE = 0x40000,
    FACTORY_RPRC = 0x40080,
    INITIALIZER = 0x6b210,
    INITIALIZER_BYTES = 0xcaf8,
    INITIALIZER_TAIL = 60,
    MODEL_BYTES = 43500,
    READ_BYTES = 128,
};

_Static_assert(sizeof(Fp2RadarPersonModel) == MODEL_BYTES, "Person model size changed");

static uint32_t word(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
        (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static uint32_t crc32(uint32_t crc, const uint8_t *bytes, size_t size) {
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
        }
    }
    return crc;
}

static bool supported(Fp2MssPersonAssetRead read, void *context) {
    uint8_t header[128];
    if (!read(context, FACTORY_PACKAGE, header, sizeof(header)) ||
        word(header) != UINT32_C(0x5254534d) || word(header + 4) != 3 ||
        word(header + 8) != 0x37 || word(header + 12) != UINT32_C(0xc25562ad) ||
        word(header + 16) != UINT32_C(0xac7271e4) || word(header + 20) != 0xaab80 ||
        word(header + 24) != 1 || word(header + 28) != UINT32_C(0x35510000) ||
        word(header + 32) != 0x80 || word(header + 36) != UINT32_C(0x71f52047) ||
        word(header + 40) != UINT32_C(0x2032fc0c) || word(header + 44) != 0x37c88 ||
        word(header + 124) != UINT32_C(0x444e454d)) return false;
    if (!read(context, FACTORY_RPRC, header, 24) ||
        word(header) != UINT32_C(0x43525052) || word(header + 4) != 0x23508 ||
        word(header + 8) != 0 || word(header + 12) != 4 || word(header + 16) != 1) return false;
    // Pin the initializer's RPRC load address/length. The enclosing
    // hashes are identities, while the actual bytes consumed are CRC checked.
    if (!read(context, INITIALIZER - 24, header, 24) ||
        word(header) != 0x2b1d8 || word(header + 4) != 0 || word(header + 8) != INITIALIZER_BYTES ||
        word(header + 12) != 0 || word(header + 16) != 0 || word(header + 20) != 0) return false;
    uint32_t crc = UINT32_MAX;
    for (unsigned position = 0; position < INITIALIZER_BYTES; position += READ_BYTES) {
        const size_t count = INITIALIZER_BYTES - position < READ_BYTES ?
            INITIALIZER_BYTES - position : READ_BYTES;
        if (!read(context, INITIALIZER + position, header, count)) return false;
        crc = crc32(crc, header, count);
    }
    return ~crc == UINT32_C(0x7908e89e);
}

typedef struct {
    Fp2MssPersonAssetRead read;
    void *context;
    uint32_t position, fetched;
    uint8_t bytes[READ_BYTES];
} Reader;

static bool byte(Reader *reader, unsigned *value) {
    if (reader->position >= INITIALIZER_BYTES - INITIALIZER_TAIL) return false;
    if (reader->position == reader->fetched) {
        const size_t count = INITIALIZER_BYTES - reader->fetched < READ_BYTES ?
            INITIALIZER_BYTES - reader->fetched : READ_BYTES;
        if (!reader->read(reader->context, INITIALIZER + reader->fetched, reader->bytes, count)) return false;
        reader->fetched += (uint32_t)count;
    }
    *value = reader->bytes[reader->position++ % READ_BYTES];
    return true;
}

static bool decode(Fp2RadarPersonModel *model, Fp2MssPersonAssetRead read, void *context) {
    Reader reader = {.read=read, .context=context};
    unsigned handler;
    if (!byte(&reader, &handler) || handler != 1) return false;
    uint8_t *output = (uint8_t *)model;
    unsigned written = 0;
    while (written < MODEL_BYTES) {
        unsigned flags;
        if (!byte(&reader, &flags)) return false;
        for (unsigned bit = 0; bit < 8 && written < MODEL_BYTES; ++bit) {
            unsigned first, second;
            if (!byte(&reader, &first)) return false;
            if (flags & (1u << bit)) {
                output[written++] = (uint8_t)first;
                continue;
            }
            if (!byte(&reader, &second)) return false;
            const unsigned distance = ((first << 4) | (second >> 4)) + 1u;
            unsigned length = (second & 15u) + 3u;
            if (length == 18) {
                unsigned extension;
                if (!byte(&reader, &extension)) return false;
                if (extension & 128u) {
                    unsigned high;
                    if (!byte(&reader, &high)) return false;
                    extension = (extension & 127u) | high << 7;
                }
                length += extension;
            }
            if (distance == 4096 || distance > written) return false;
            // The initializer continues after the model. Its next data are not
            // needed; allow the final back-reference to cross this prefix end.
            if (length > MODEL_BYTES - written) length = MODEL_BYTES - written;
            while (length-- != 0) {
                output[written] = output[written - distance];
                ++written;
            }
        }
    }
    return ~crc32(UINT32_MAX, output, MODEL_BYTES) == UINT32_C(0xa1453517);
}

bool fp2_mss_person_asset_load(Fp2RadarPersonModel *model,
                                Fp2MssPersonAssetRead read, void *context) {
    if (!model) return false;
    if (read && supported(read, context) && decode(model, read, context)) return true;
    memset(model, 0, sizeof(*model));
    return false;
}
