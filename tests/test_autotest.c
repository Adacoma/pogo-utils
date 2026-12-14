/* Run the actual sender through multiple rounds and feed its IR packets to
 * the probe. Lose a chunk intentionally and let the next repeat complete it. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "autotest_stubs/pogobase.h"
#include "examples/autotest/runner.h"
#include "examples/probe/capture.h"
#include "examples/probe/protocol.h"

#include <assert.h>
#include <string.h>

static probe_capture_t probe;
static uint8_t flash[POGO_FLASH_FILE_USER_PAGES][POGO_FLASH_FILE_PAGE_SIZE];
static unsigned reads, packets, begins;
static uint16_t motor_power[3];
static unsigned pulse_ticks[3];

uint16_t pogobot_helper_getid(void) { return 31023; }
void pogobot_motor_set(motor_id motor, uint16_t power) { motor_power[motor] = power; }
void pogobot_led_setColor(uint8_t r, uint8_t g, uint8_t b) { (void)r; (void)g; (void)b; }
void pogobot_led_setColors(uint8_t r, uint8_t g, uint8_t b, uint8_t led) {
    (void)r; (void)g; (void)b;
    assert(led < 5);
}
void pogobot_imu_read(float *acc, float *gyro) {
    acc[2] = 0;
    gyro[2] = 0;
    ++reads;
}
int16_t pogobot_battery_voltage_read(void) { return INT16_MAX; }
int16_t pogobot_photosensors_read(uint8_t sensor) { return 150 + sensor; }
void pogobot_infrared_set_power(uint8_t power) { assert(power == 3); }

uint32_t pogobot_infrared_sendLongMessage_omniGen(uint8_t *packet, uint16_t len) {
    assert(len <= MAX_PAYLOAD_SIZE_BYTES);
    assert(reads == AUTOTEST_ROUNDS);
    assert(motor_power[0] == 0 && motor_power[1] == 0 && motor_power[2] == 0);
    if (packet[4] == PROBE_FILE_BEGIN) ++begins;
    if (++packets != 3) probe_capture_receive(&probe, pogobot_helper_getid(), packet, len);
    return 0;
}

void read_page_flash(uint16_t page, char *out) { memcpy(out, flash[page], sizeof(flash[page])); }
void write_page_flash(uint16_t page, const void *in) { memcpy(flash[page], in, sizeof(flash[page])); }

int main(void) {
    memset(flash, 0xff, sizeof(flash));
    autotest_t test;
    autotest_init(&test);
    for (unsigned tick = 0; tick < 2000 && begins < 3; ++tick) {
        autotest_step(&test);
        unsigned active = 0;
        for (unsigned m = 0; m < 3; ++m) {
            if (motor_power[m] == 0) continue;
            ++active;
            ++pulse_ticks[m];
        }
        assert(active <= 1);
    }
    assert(begins == 3 && reads == AUTOTEST_ROUNDS);
    for (unsigned m = 0; m < 3; ++m)
        assert(pulse_ticks[m] == 10u * AUTOTEST_ROUNDS);
    assert(probe.count == 1 && probe.dropped > 0);
    const probe_record_t *file = &probe.records[0];
    assert(file->sender == 31023 && file->complete && file->received == test.length);
    assert(memcmp(probe.bytes + file->offset + file->name_length, test.report, test.length) == 0);
    assert(strstr(test.report, "31023,sim,overall,skip,") != NULL);

    uint8_t page[POGO_FLASH_FILE_PAGE_SIZE];
    pogo_flash_file_info_t info;
    assert(pogo_flash_file_find_by_name("autotest-1.csv", &info) == POGO_FLASH_FILE_OK);
    assert(info.size_bytes == test.length);
    assert(pogo_flash_file_read_page_secure(info.id, 0, page, NULL) == POGO_FLASH_FILE_OK);
    uint16_t offset = 0;
    for (uint16_t i = 0; i < info.page_count; ++i) {
        assert(pogo_flash_file_read_page_fast(info.id, i, page, NULL) == POGO_FLASH_FILE_OK);
        unsigned count = test.length - offset;
        if (count > sizeof(page)) count = sizeof(page);
        assert(memcmp(page, test.report + offset, count) == 0);
        offset += count;
    }
    assert(offset == test.length);
    assert(pogo_flash_file_find(2, &info) == POGO_FLASH_FILE_NOT_FOUND);
    return 0;
}
