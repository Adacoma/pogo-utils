#include "capture.h"
#include "protocol.h"

#include <string.h>

_Static_assert(PROBE_DATA_BYTES > 0 && PROBE_DATA_BYTES <= UINT16_MAX,
               "capture offsets must fit uint16_t");
_Static_assert(PROBE_MAX_RECORDS > 0 && PROBE_MAX_RECORDS < UINT16_MAX,
               "capture record count must fit uint16_t");

static uint16_t get16(const uint8_t *bytes) {
    return (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
}

void probe_capture_clear(probe_capture_t *capture) {
    capture->used = capture->count = 0;
    capture->dropped = 0;
}

static probe_record_t *reserve_record(probe_capture_t *capture, uint16_t sender,
                                      uint16_t length, uint8_t name_length) {
    uint32_t reserved = (uint32_t)length + name_length;
    if (capture->count == PROBE_MAX_RECORDS ||
        reserved > PROBE_DATA_BYTES - capture->used) return NULL;
    uint16_t index = capture->count++;
    probe_record_t *record = &capture->records[index];
    *record = (probe_record_t){
        .sender = sender, .offset = capture->used,
        .length = length, .name_length = name_length, .next = UINT16_MAX, .first = true,
    };
    /* One shared arena lets a busy sender use spare room. Link each sender's
     * records in arrival order without giving every sender a fixed-size buffer. */
    for (uint16_t i = index; i > 0; --i) {
        probe_record_t *previous = &capture->records[i - 1];
        if (previous->sender == sender) {
            previous->next = index;
            record->first = false;
            break;
        }
    }
    capture->used += (uint16_t)reserved;
    return record;
}

static bool safe_name(const uint8_t *name, uint16_t length) {
    if (length == 0 || length > POGO_FLASH_FILE_MAX_NAME) return false;
    for (uint16_t i = 0; i < length; ++i) {
        uint8_t c = name[i];
        if (!(c >= 'A' && c <= 'Z') && !(c >= 'a' && c <= 'z') &&
            !(c >= '0' && c <= '9') && c != '.' && c != '_' && c != '-') return false;
    }
    return true;
}

static bool receive_file(probe_capture_t *capture, uint16_t sender,
                         const uint8_t *payload, uint16_t length) {
    if (length < PROBE_FILE_CHUNK_BYTES) return false;
    uint16_t id = get16(payload + 5);
    uint16_t value = get16(payload + 7);
    probe_record_t *record = NULL;
    for (uint16_t i = 0; i < capture->count; ++i) {
        probe_record_t *candidate = &capture->records[i];
        if (candidate->name_length && candidate->sender == sender && candidate->transfer_id == id) {
            record = candidate;
            break;
        }
    }
    if (payload[4] == PROBE_FILE_BEGIN) {
        if (length < PROBE_FILE_BEGIN_BYTES) return false;
        const uint8_t *name = payload + PROBE_FILE_BEGIN_BYTES;
        uint16_t name_length = length - PROBE_FILE_BEGIN_BYTES;
        if (!safe_name(name, name_length)) return false;
        uint32_t crc = 0;
        for (unsigned i = 0; i < 4; ++i) crc |= (uint32_t)payload[9 + i] << (8u * i);
        if (value == 0 && crc != 0) return false;
        if (record != NULL) {
            /* An exact repeated header can be ignored without allocating again. */
            return record->length == value && record->crc32 == crc &&
                record->name_length == name_length &&
                memcmp(capture->bytes + record->offset, name, name_length) == 0;
        }
        record = reserve_record(capture, sender, value, (uint8_t)name_length);
        if (record == NULL) return false;
        memcpy(capture->bytes + record->offset, name, name_length);
        record->transfer_id = id;
        record->crc32 = crc;
        record->complete = value == 0;
        return true;
    }
    if (payload[4] != PROBE_FILE_CHUNK || record == NULL) return false;
    uint16_t count = length - PROBE_FILE_CHUNK_BYTES;
    if (count == 0 || value > record->length || count > record->length - value) return false;
    uint8_t *file = capture->bytes + record->offset + record->name_length;
    const uint8_t *chunk = payload + PROBE_FILE_CHUNK_BYTES;
    /* Accept exact repeats but keep only the contiguous prefix. A gap may
     * be retried by the sender starting at the first missing offset. */
    if (value < record->received)
        return count <= record->received - value && memcmp(file + value, chunk, count) == 0;
    if (value != record->received) return false;
    memcpy(file + value, chunk, count);
    record->received += count;
    if (record->received < record->length) return true;
    record->complete = probe_crc32(file, record->length) == record->crc32;
    return record->complete;
}

void probe_capture_receive(probe_capture_t *capture, uint16_t sender,
                           const uint8_t *payload, uint16_t length) {
    /* Reserve the PBR1 prefix for file transfers. Store other payloads verbatim. */
    if (length >= 4 && memcmp(payload, PROBE_FILE_MAGIC, 4) == 0) {
        if (receive_file(capture, sender, payload, length)) return;
    } else {
        probe_record_t *record = reserve_record(capture, sender, length, 0);
        if (record != NULL) {
            memcpy(capture->bytes + record->offset, payload, length);
            record->received = length;
            record->complete = true;
            return;
        }
    }
    if (capture->dropped != UINT32_MAX) ++capture->dropped;
}

/* The same emitter measures and writes the JSON. The SDK requires the exact
 * length up front and erased padding on the last page. One page of scratch
 * avoids allocating a second copy of the complete capture in RAM. */
typedef struct {
    pogo_flash_file_writer_t *writer; /* NULL in the measuring pass. */
    uint32_t length;
    size_t used;
    uint8_t page[POGO_FLASH_FILE_PAGE_SIZE];
    pogo_flash_file_status_t status;
} json_sink_t;

static void emit(json_sink_t *sink, const char *text, size_t length) {
    if (sink->status != POGO_FLASH_FILE_OK) return;
    sink->length += (uint32_t)length;
    if (sink->writer == NULL) return;
    while (length > 0) {
        size_t count = sizeof(sink->page) - sink->used;
        if (count > length) count = length;
        memcpy(sink->page + sink->used, text, count);
        sink->used += count;
        text += count;
        length -= count;
        if (sink->used == sizeof(sink->page)) {
            sink->status = pogo_flash_file_write_page(sink->writer, sink->page);
            sink->used = 0;
            if (sink->status != POGO_FLASH_FILE_OK) return;
        }
    }
}

static void literal(json_sink_t *sink, const char *text) {
    emit(sink, text, strlen(text));
}

static void number(json_sink_t *sink, uint32_t value) {
    char digits[10];
    size_t offset = sizeof(digits);
    do {
        digits[--offset] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value > 0);
    emit(sink, digits + offset, sizeof(digits) - offset);
}

static void hex_data(json_sink_t *sink, const uint8_t *data, uint16_t length) {
    if (sink->writer == NULL) {
        sink->length += (uint32_t)length * 2u;
        return;
    }
    static const char digits[] = "0123456789abcdef";
    char encoded[32];
    while (length > 0 && sink->status == POGO_FLASH_FILE_OK) {
        unsigned count = length < sizeof(encoded) / 2u ? length : sizeof(encoded) / 2u;
        for (unsigned i = 0; i < count; ++i) {
            encoded[i * 2u] = digits[data[i] >> 4];
            encoded[i * 2u + 1u] = digits[data[i] & 15u];
        }
        emit(sink, encoded, count * 2u);
        data += count;
        length -= (uint16_t)count;
    }
}

static void emit_record(json_sink_t *sink, const probe_capture_t *capture,
                        const probe_record_t *record) {
    const uint8_t *data = capture->bytes + record->offset;
    if (record->name_length) {
        literal(sink, "{\"kind\":\"file\",\"name\":\"");
        emit(sink, (const char *)data, record->name_length); /* Validated ASCII. */
        literal(sink, "\",\"id\":");
        number(sink, record->transfer_id);
        literal(sink, ",\"size\":");
        number(sink, record->length);
        literal(sink, ",\"crc32\":");
        number(sink, record->crc32);
        literal(sink, record->complete ? ",\"complete\":true" : ",\"complete\":false");
        literal(sink, ",\"hex\":\"");
        data += record->name_length;
    } else {
        literal(sink, "{\"kind\":\"packet\",\"hex\":\"");
    }
    hex_data(sink, data, record->received);
    literal(sink, "\"}");
}

static void emit_capture(json_sink_t *sink, const probe_capture_t *capture) {
    literal(sink, "{");
    for (uint16_t i = 0; i < capture->count; ++i) {
        if (!capture->records[i].first) continue;
        if (i != 0) literal(sink, ",");
        literal(sink, "\"");
        number(sink, capture->records[i].sender);
        literal(sink, "\":[");
        for (uint16_t j = i; j != UINT16_MAX; j = capture->records[j].next) {
            if (j != i) literal(sink, ",");
            emit_record(sink, capture, &capture->records[j]);
        }
        literal(sink, "]");
    }
    literal(sink, "}\n");
}

pogo_flash_file_status_t probe_capture_save(const probe_capture_t *capture,
                                           const char *name, uint8_t *saved_id) {
    size_t name_length = strlen(name);
    if (name_length > POGO_FLASH_FILE_MAX_NAME ||
        !safe_name((const uint8_t *)name, (uint16_t)name_length))
        return POGO_FLASH_FILE_INVALID_ARGUMENT;
    /* Check every catalog before creating. Only first-use flash may be
     * initialized automatically by the SDK in this example. */
    pogo_flash_file_status_t status = pogo_flash_file_check();
    if (status != POGO_FLASH_FILE_OK && status != POGO_FLASH_FILE_UNFORMATTED) return status;
    uint8_t id = 1;
    if (status == POGO_FLASH_FILE_OK) {
        pogo_flash_file_info_t info;
        status = pogo_flash_file_find_by_name(name, &info);
        if (status == POGO_FLASH_FILE_OK) return POGO_FLASH_FILE_NAME_EXISTS;
        if (status != POGO_FLASH_FILE_NOT_FOUND) return status;
        for (; id <= POGO_FLASH_FILE_MAX_FILES; ++id) {
            status = pogo_flash_file_find(id, &info);
            if (status == POGO_FLASH_FILE_NOT_FOUND) break;
            if (status != POGO_FLASH_FILE_OK) return status;
        }
        if (id > POGO_FLASH_FILE_MAX_FILES) return POGO_FLASH_FILE_NO_SPACE;
    }

    json_sink_t sink = {0};
    emit_capture(&sink, capture);
    pogo_flash_file_writer_t writer;
    status = pogo_flash_file_write_begin_create_bytes(&writer, id, name, sink.length, 1, NULL);
    if (status != POGO_FLASH_FILE_OK) return status;
    sink.writer = &writer;
    sink.length = 0;
    emit_capture(&sink, capture);
    if (sink.status == POGO_FLASH_FILE_OK && sink.used > 0) {
        memset(sink.page + sink.used, 0xff, sizeof(sink.page) - sink.used);
        sink.status = pogo_flash_file_write_page(&writer, sink.page);
    }
    if (sink.status == POGO_FLASH_FILE_OK) sink.status = pogo_flash_file_write_finish(&writer);
    if (sink.status != POGO_FLASH_FILE_OK) pogo_flash_file_write_abort(&writer);
    else if (saved_id != NULL) *saved_id = id;
    return sink.status;
}
