#ifndef PROBE_PROTOCOL_H
#define PROBE_PROTOCOL_H

/* Sender-side helpers for long IR packets. See README.md for framing. */
#include <stdint.h>
#include <string.h>

#define PROBE_FILE_MAGIC "PBR1"
enum {
    PROBE_FILE_BEGIN = 1,
    PROBE_FILE_CHUNK = 2,
    PROBE_FILE_BEGIN_BYTES = 13,
    PROBE_FILE_CHUNK_BYTES = 9
};

static inline void probe_file_header(uint8_t *header, uint8_t kind,
                                     uint16_t id, uint16_t value) {
    memcpy(header, PROBE_FILE_MAGIC, 4);
    header[4] = kind;
    header[5] = (uint8_t)id;
    header[6] = (uint8_t)(id >> 8);
    header[7] = (uint8_t)value;
    header[8] = (uint8_t)(value >> 8);
}

/* Append the filename or payload directly after the generated header. */
static inline void probe_file_begin(uint8_t *header, uint16_t id,
                                    uint16_t length, uint32_t crc32) {
    probe_file_header(header, PROBE_FILE_BEGIN, id, length);
    for (unsigned i = 0; i < 4; ++i) header[9 + i] = (uint8_t)(crc32 >> (8u * i));
}

static inline void probe_file_chunk(uint8_t *header, uint16_t id, uint16_t offset) {
    probe_file_header(header, PROBE_FILE_CHUNK, id, offset);
}

static inline uint32_t probe_crc32(const uint8_t *bytes, uint16_t length) {
    uint32_t crc = UINT32_MAX;
    for (uint16_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (UINT32_C(0xedb88320) & (0u - (crc & 1u)));
    }
    return ~crc;
}

#endif
