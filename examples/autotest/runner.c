/** Repeated Pogobios-style peripheral checks with an integer-only CSV report. */
#include "pogobase.h"
#include "runner.h"

#include <stdio.h>
#include <string.h>

#if defined(REAL_ROBOT) && defined(CSR_SPI_CS_BASE)
#include "magnetometer.h"
#endif

#if AUTOTEST_SAVE
#include <pffs/flash_file.h>
#endif
#if AUTOTEST_BROADCAST
#include "../probe/protocol.h"
#endif

enum { SAMPLE, LEDS, MOTORS, FINISH, DONE, REPORT_ERROR };
#if AUTOTEST_BROADCAST
static const char name[] = "autotest.csv";
#endif
static const char header[] =
    "robot,platform,round,result,led,motors,imu,acc_z_milli,adc,battery_mv,"
    "light_back,light_fl,light_fr,magnetometer,mag_id,ir,ir_ok_mask,ir_test_mask\n";

static void stop_motors(void) {
    pogobot_motor_set(motorR, motorStop);
    pogobot_motor_set(motorL, motorStop);
    pogobot_motor_set(motorB, motorStop);
}

#if defined(REAL_ROBOT) && defined(CSR_IR_RX0_BASE)
/** Exercise one physical TX/RX pair at a time as in Pogobios. Bound FIFO
 * draining and restore the prior echo cancellation, power and TX mask. */
static uint8_t ir_loopback(uint16_t robot, uint8_t round) {
    uint8_t passed = 0;
    uint32_t tx_mask = ir_tx_conf_tx_mask_read();
    for (uint8_t channel = 0; channel < IR_RX_COUNT; ++channel) {
        /* Identify this robot and round in the pattern so a nearby robot's
         * concurrent loopback does not count as a successful local echo. */
        ir_uart_word_t pattern[] = {'A', 'T', (uint8_t)robot, (uint8_t)(robot >> 8),
                                   round, channel, 'O', 'K'};
        const unsigned length = sizeof(pattern) / sizeof(*pattern);
        uint32_t config = IRn_rx_conf_read(channel);
        IRn_rx_conf_write(channel, ir_rx0_conf_echo_cancel_replace(config, 0));
        IRn_conf_tx_power_write(channel, 1);
        unsigned drained = 0;
        while (drained < 256 && ir_uart_read_nonblock(channel)) {
            (void)ir_uart_read(channel);
            ++drained;
        }
        if (!ir_uart_read_nonblock(channel) &&
            IRn_tx_write_msg(1u << channel, pattern, length) == 0) {
            msleep(5);
            unsigned count = 0;
            bool matches = true;
            while (count < length && ir_uart_read_nonblock(channel)) {
                if ((uint8_t)ir_uart_read(channel) != pattern[count]) matches = false;
                ++count;
            }
            if (matches && count == length && !ir_uart_read_nonblock(channel))
                passed |= (uint8_t)(1u << channel);
        }
        IRn_rx_conf_write(channel, config);
    }
    ir_tx_conf_tx_mask_write(tx_mask);
    return passed;
}
#endif

static void report_error(autotest_t *test) {
    test->phase = REPORT_ERROR;
    stop_motors();
    pogobot_led_setColor(25, 0, 0);
    puts("Autotest could not write the report");
}

static void sample_round(autotest_t *test) {
    uint16_t robot = pogobot_helper_getid();
    float acc[3] = {0}, gyro[3] = {0};
    int32_t z_milli = 0;
    int battery = 0, back = 0, left = 0, right = 0, mag_id = 0;
    unsigned ir_mask = 0, ir_test_mask = 0;
    const char *imu = "skip", *adc = "skip", *mag = "skip", *ir = "skip";
    bool pass = true;
#ifdef REAL_ROBOT
    const char *platform = "robot";
#ifdef CSR_SPI_CS_BASE
    pogobot_imu_read(acc, gyro);
    /* The range comparison also rejects NaN and infinities before conversion. */
    if (acc[2] >= -1000.0f && acc[2] <= 1000.0f) z_milli = (int32_t)(acc[2] * 1000.0f);
    bool imu_ok = acc[2] > -10.0f && acc[2] < -8.0f; /* Upright at rest. */
    imu = imu_ok ? "pass" : "fail";
    battery = pogobot_battery_voltage_read();
    back = pogobot_photosensors_read(p_B);
    left = pogobot_photosensors_read(p_FL);
    right = pogobot_photosensors_read(p_FR);
    bool adc_ok = battery >= 2000 && battery <= 3700; /* Pogobios thresholds. */
    adc = adc_ok ? "pass" : "fail";
    magn_begin();
    spi_single_tx(LIS2MDL_WHO_AM_I | LIS2MDL_SPI_READ_MASK);
    mag_id = spi_single_rx();
    magn_end();
    bool mag_ok = mag_id == LIS2MDL_WHO_AM_I_VALUE;
    mag = mag_ok ? "pass" : "fail";
    pass = imu_ok && adc_ok && mag_ok;
#else
    (void)acc;
    (void)gyro;
#endif
#ifdef CSR_IR_RX0_BASE
    ir_mask = ir_loopback(robot, test->round);
    ir_test_mask = IR_RX_BITMASK_ALL;
    ir = ir_mask == ir_test_mask ? "pass" : "fail";
    pass = pass && ir_mask == ir_test_mask;
#endif
#else
    /* Pogosim's IMU has no gravity, and its battery returns a placeholder.
     * Save the modeled readings, with physical checks marked as skipped. */
    const char *platform = "sim";
    pogobot_imu_read(acc, gyro);
    if (acc[2] >= -1000.0f && acc[2] <= 1000.0f) z_milli = (int32_t)(acc[2] * 1000.0f);
    battery = pogobot_battery_voltage_read();
    back = pogobot_photosensors_read(p_B);
    left = pogobot_photosensors_read(p_FL);
    right = pogobot_photosensors_read(p_FR);
#endif
    const char *result = "skip";
    if (strcmp(imu, "skip") || strcmp(adc, "skip") || strcmp(mag, "skip") || strcmp(ir, "skip")) {
        result = pass ? "pass" : "fail";
        ++test->checked_rounds;
        if (!pass) ++test->failed_rounds;
    }
    size_t available = sizeof(test->report) - test->length;
    int count = snprintf(test->report + test->length, available,
        "%u,%s,%u,%s,manual,%s,%s,%ld,%s,%d,%d,%d,%d,%s,%d,%s,%u,%u\n",
        (unsigned)robot, platform, (unsigned)test->round, result,
        AUTOTEST_MOTORS ? "manual" : "skip", imu, (long)z_milli, adc, battery,
        back, left, right, mag, mag_id, ir, ir_mask, ir_test_mask);
    if (count < 0 || (size_t)count >= available) {
        report_error(test);
        return;
    }
    test->length += (uint16_t)count;
    test->phase = LEDS;
}

static void exercise_led(autotest_t *test) {
#ifdef RGB_LEDS
    enum { LED_COUNT = RGB_LEDS };
#elif defined(SIMULATOR)
    enum { LED_COUNT = 5 };
#else
    enum { LED_COUNT = 1 };
#endif
    unsigned led = test->index / 4u;
    unsigned color = test->index % 4u;
    uint8_t red = color == 2 ? 25 : 0;
    uint8_t green = color == 1 ? 25 : 0;
    uint8_t blue = color == 0 ? 25 : 0;
#if defined(RGB_LEDS) || defined(SIMULATOR)
    pogobot_led_setColors(red, green, blue, (uint8_t)led);
#else
    (void)led;
    pogobot_led_setColor(red, green, blue);
#endif
    if (++test->index == LED_COUNT * 4u) {
        test->index = 0;
        test->phase = MOTORS;
    }
    test->wait = color == 3 ? 0 : 2; /* 300 ms at 10 Hz, starting with this tick. */
}

static void exercise_motor(autotest_t *test) {
    stop_motors();
#if AUTOTEST_MOTORS
    /* Separate pulses with one idle tick and stop before advancing. */
    static const motor_id motors[] = {motorR, motorL, motorB};
    if (test->index < 6u) {
        if (test->index % 2u == 0) {
            pogobot_motor_set(motors[test->index / 2u], motorFull);
            test->wait = 9; /* One second. */
        }
        ++test->index;
        return;
    }
#endif
    test->index = 0;
    test->phase = test->round == AUTOTEST_ROUNDS ? FINISH : SAMPLE;
    test->wait = 4; /* Give the chassis time to settle before the next sample. */
}

#if AUTOTEST_SAVE
static pogo_flash_file_status_t save_report(const autotest_t *test) {
    pogo_flash_file_status_t status = pogo_flash_file_check();
    if (status != POGO_FLASH_FILE_OK && status != POGO_FLASH_FILE_UNFORMATTED) return status;
    for (uint8_t id = 1; id <= POGO_FLASH_FILE_MAX_FILES; ++id) {
        if (status != POGO_FLASH_FILE_UNFORMATTED) {
            pogo_flash_file_info_t info;
            status = pogo_flash_file_find(id, &info);
            if (status == POGO_FLASH_FILE_OK) continue;
            if (status != POGO_FLASH_FILE_NOT_FOUND) return status;
        }
        char filename[sizeof("autotest-255.csv")];
        snprintf(filename, sizeof(filename), "autotest-%u.csv", (unsigned)id);
        status = pogo_flash_file_create_bytes(id, filename, test->length, 1,
                                             (const uint8_t *)test->report);
        if (status == POGO_FLASH_FILE_NAME_EXISTS) continue;
        if (status == POGO_FLASH_FILE_OK)
            printf("Autotest saved %s at ID %u\n", filename, (unsigned)id);
        return status;
    }
    return POGO_FLASH_FILE_NO_SPACE;
}
#endif

#if AUTOTEST_BROADCAST
enum { CHUNK_BYTES = 32 };
_Static_assert(MAX_PAYLOAD_SIZE_BYTES >= PROBE_FILE_CHUNK_BYTES + CHUNK_BYTES,
               "autotest chunk must fit in an SDK packet");

static unsigned random_pause(autotest_t *test, unsigned max_ticks) {
    test->random = test->random * UINT32_C(1664525) + UINT32_C(1013904223);
    return (test->random >> 16) % max_ticks;
}

static void broadcast_step(autotest_t *test) {
    uint8_t packet[PROBE_FILE_CHUNK_BYTES + CHUNK_BYTES];
    if (test->begin) {
        probe_file_begin(packet, test->transfer_id, test->length, test->crc);
        memcpy(packet + PROBE_FILE_BEGIN_BYTES, name, sizeof(name) - 1u);
        if (pogobot_infrared_sendLongMessage_omniGen(packet,
                PROBE_FILE_BEGIN_BYTES + sizeof(name) - 1u) == 0) {
            test->begin = false;
        }
    } else {
        uint16_t count = test->length - test->offset;
        if (count > CHUNK_BYTES) count = CHUNK_BYTES;
        probe_file_chunk(packet, test->transfer_id, test->offset);
        memcpy(packet + PROBE_FILE_CHUNK_BYTES, test->report + test->offset, count);
        if (pogobot_infrared_sendLongMessage_omniGen(packet, PROBE_FILE_CHUNK_BYTES + count) == 0) {
            test->offset += count;
        }
        if (test->offset == test->length) {
            test->offset = 0;
            test->begin = true;
        }
    }
    /* Different sender IDs seed different delays to reduce collisions. */
    test->wait = (uint8_t)(test->begin ? 19u + random_pause(test, 12) : 1u + random_pause(test, 3));
}
#endif

static void finish(autotest_t *test) {
    unsigned robot = pogobot_helper_getid();
    const char *result = test->checked_rounds == 0 ? "skip" :
        (test->failed_rounds == 0 ? "pass" : "fail");
#ifdef REAL_ROBOT
    const char *platform = "robot";
#else
    const char *platform = "sim";
#endif
    size_t available = sizeof(test->report) - test->length;
    int count = snprintf(test->report + test->length, available,
        "%u,%s,overall,%s,,,,,,,,,,,,,,\n", robot, platform, result);
    if (count < 0 || (size_t)count >= available) {
        report_error(test);
        return;
    }
    test->length += (uint16_t)count;
    printf("Autotest robot %u completed %u rounds (%u failed)\n",
           robot, (unsigned)test->round, (unsigned)test->failed_rounds);
    bool failed = test->failed_rounds != 0;
#if AUTOTEST_SAVE
    pogo_flash_file_status_t status = save_report(test);
    if (status != POGO_FLASH_FILE_OK) {
        printf("Autotest save failed (%s)\n", pogo_flash_file_status_string(status));
        failed = true;
    }
#endif
#if AUTOTEST_BROADCAST
    test->crc = probe_crc32((const uint8_t *)test->report, test->length);
    test->transfer_id = (uint16_t)(test->crc ^ (test->crc >> 16));
    test->random = robot;
    test->begin = true;
    test->wait = (uint8_t)random_pause(test, 24);
    pogobot_infrared_set_power(3);
#endif
    pogobot_led_setColor(failed ? 25 : 0, failed ? 0 : 25, 0);
    test->phase = DONE;
}

void autotest_init(autotest_t *test) {
    memset(test, 0, sizeof(*test));
    memcpy(test->report, header, sizeof(header) - 1u);
    test->length = sizeof(header) - 1u;
    stop_motors();
    test->wait = (uint8_t)(4u + pogobot_helper_getid() % 10u);
}

void autotest_step(autotest_t *test) {
    if (test->wait != 0) {
        --test->wait;
        return;
    }
    switch (test->phase) {
    case SAMPLE:
        ++test->round;
        sample_round(test);
        break;
    case LEDS:
        exercise_led(test);
        break;
    case MOTORS:
        exercise_motor(test);
        break;
    case FINISH:
        finish(test);
        break;
    case DONE:
#if AUTOTEST_BROADCAST
        broadcast_step(test);
#endif
        break;
    case REPORT_ERROR:
        break;
    }
}
