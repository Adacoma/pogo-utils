#ifndef PROBE_CAPTURE_H
#define PROBE_CAPTURE_H

#include <pffs/flash_file.h>

/* Bounds apply per probe. File headers reserve room for the declared length
 * so a transfer which fits can finish even if other senders fill the buffer. */
#ifndef PROBE_DATA_BYTES
#define PROBE_DATA_BYTES 8192u
#endif
#ifndef PROBE_MAX_RECORDS
#define PROBE_MAX_RECORDS 96u
#endif

typedef struct {
    uint32_t crc32;             /* Expected CRC of the complete file. */
    uint16_t sender, offset, length, received, transfer_id;
    uint16_t next;              /* Next record for sender, or UINT16_MAX. */
    uint8_t name_length;        /* Zero for ordinary packets. */
    bool complete, first;
} probe_record_t;

typedef struct {
    probe_record_t records[PROBE_MAX_RECORDS];
    uint8_t bytes[PROBE_DATA_BYTES];
    uint16_t used, count;
    uint32_t dropped;           /* Malformed, unmatched, or out of room. */
} probe_capture_t;

/** Reset the capture without clearing inaccessible payload bytes. */
void probe_capture_clear(probe_capture_t *capture);

/** Accept a single sender-bearing IR payload while reception is enabled. */
void probe_capture_receive(probe_capture_t *capture, uint16_t sender,
                           const uint8_t *payload, uint16_t length);

/** Create a JSON snapshot at the first free PFFS ID. An existing name is an
 * error. A virgin catalog can be initialized. A failed save keeps the capture. */
pogo_flash_file_status_t probe_capture_save(const probe_capture_t *capture,
                                           const char *name, uint8_t *saved_id);

#endif
