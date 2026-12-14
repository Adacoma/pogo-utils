/* Host flash fixture for the probe's packet ingestion and SDK snapshot writer. */
#ifdef NDEBUG
#undef NDEBUG  /* Execute storage operations and assertions in release builds. */
#endif

#include "examples/probe/capture.h"
#include "examples/probe/protocol.h"
#include "pogobot.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash[POGO_FLASH_FILE_USER_PAGES][POGO_FLASH_FILE_PAGE_SIZE];
static unsigned programs;
static probe_capture_t capture;

void read_page_flash(uint16_t page, char *out) {
    assert(page < POGO_FLASH_FILE_USER_PAGES);
    memcpy(out, flash[page], sizeof(flash[page]));
}

void write_page_flash(uint16_t page, const void *in) {
    assert(page < POGO_FLASH_FILE_USER_PAGES);
    memcpy(flash[page], in, sizeof(flash[page]));
    ++programs;
}

static void check_snapshot(void) {
    uint8_t id = 0;
    assert(probe_capture_save(&capture, "probe.json", &id) == POGO_FLASH_FILE_OK);
    assert(id == 2);
    pogo_flash_file_info_t info;
    uint8_t page[POGO_FLASH_FILE_PAGE_SIZE];
    assert(pogo_flash_file_read_page_secure(id, 0, page, &info) == POGO_FLASH_FILE_OK);
    assert(info.size_bytes > sizeof(page));
    for (uint16_t i = 0; i < info.page_count; ++i) {
        assert(pogo_flash_file_read_page_fast(id, i, page, NULL) == POGO_FLASH_FILE_OK);
        unsigned bytes = info.size_bytes - (unsigned)i * sizeof(page);
        if (bytes > sizeof(page)) bytes = sizeof(page);
        assert(fwrite(page, 1, bytes, stdout) == bytes);
    }
    unsigned before = programs;
    assert(probe_capture_save(&capture, "probe.json", NULL) == POGO_FLASH_FILE_NAME_EXISTS);
    flash[0][255] ^= 1u;
    assert(probe_capture_save(&capture, "new.json", NULL) == POGO_FLASH_FILE_CORRUPT_CATALOG);
    assert(programs == before);
}

int main(void) {
    memset(flash, 0xff, sizeof(flash));
    assert(probe_capture_save(&capture, "empty.json", NULL) == POGO_FLASH_FILE_OK);
    assert(probe_crc32((const uint8_t *)"123456789", 9) == UINT32_C(0xcbf43926));
    const uint8_t binary[] = {0, 0xff, '"', '\\'};
    uint8_t packet[PROBE_FILE_BEGIN_BYTES + 8];
    uint32_t crc = probe_crc32(binary, sizeof(binary));
    probe_capture_receive(&capture, 31023, binary, sizeof(binary));
    probe_file_begin(packet, 8, sizeof(binary), crc);
    memcpy(packet + PROBE_FILE_BEGIN_BYTES, "demo.bin", 8);
    for (unsigned i = 0; i < 2; ++i)
        probe_capture_receive(&capture, 31023, packet, sizeof(packet));
    probe_capture_receive(&capture, 3, packet, sizeof(packet)); /* Same transfer ID. */
    probe_capture_receive(&capture, 9, packet, sizeof(packet)); /* Invalid CRC below. */
    probe_capture_receive(&capture, 31023, binary, 1);
    probe_file_chunk(packet, 8, 2);
    memcpy(packet + PROBE_FILE_CHUNK_BYTES, binary + 2, 2);
    probe_capture_receive(&capture, 31023, packet, PROBE_FILE_CHUNK_BYTES + 2);
    assert(capture.dropped == 1); /* Offset gap. */
    probe_file_chunk(packet, 8, 0);
    memcpy(packet + PROBE_FILE_CHUNK_BYTES, binary, sizeof(binary));
    probe_capture_receive(&capture, 3, packet, PROBE_FILE_CHUNK_BYTES + 2);
    probe_capture_receive(&capture, 31023, packet, PROBE_FILE_CHUNK_BYTES + sizeof(binary));
    packet[PROBE_FILE_CHUNK_BYTES] ^= 1;
    probe_capture_receive(&capture, 9, packet, PROBE_FILE_CHUNK_BYTES + sizeof(binary));
    assert(capture.dropped == 2); /* Full-length data with bad CRC. */
    check_snapshot();

    probe_capture_clear(&capture);
    probe_file_begin(packet, 1, UINT16_MAX, 0);
    memcpy(packet + PROBE_FILE_BEGIN_BYTES, "demo.bin", 8);
    probe_capture_receive(&capture, 7, packet, sizeof(packet));
    assert(capture.dropped == 1 && capture.count == 0 && capture.used == 0);
    for (unsigned i = 0; i <= PROBE_MAX_RECORDS; ++i)
        probe_capture_receive(&capture, 7, binary, sizeof(binary));
    assert(capture.count == PROBE_MAX_RECORDS && capture.dropped == 2);

    /* Once a file has reserved the last bytes, unrelated traffic must not
     * prevent its next in-order chunk from filling that reserved space. */
    probe_capture_clear(&capture);
    probe_file_begin(packet, 1, PROBE_DATA_BYTES - 8u, 0);
    memcpy(packet + PROBE_FILE_BEGIN_BYTES, "demo.bin", 8);
    probe_capture_receive(&capture, 7, packet, sizeof(packet));
    probe_capture_receive(&capture, 8, binary, sizeof(binary));
    probe_file_chunk(packet, 1, 0);
    memcpy(packet + PROBE_FILE_CHUNK_BYTES, binary, sizeof(binary));
    probe_capture_receive(&capture, 7, packet, PROBE_FILE_CHUNK_BYTES + sizeof(binary));
    assert(capture.count == 1 && capture.used == PROBE_DATA_BYTES);
    assert(capture.dropped == 1 && capture.records[0].received == sizeof(binary));
    return 0;
}
