#ifndef AUTOTEST_RUNNER_H
#define AUTOTEST_RUNNER_H

#include <stdbool.h>
#include <stdint.h>

#ifndef AUTOTEST_ROUNDS
#define AUTOTEST_ROUNDS 3
#endif
#ifndef AUTOTEST_SAVE
#define AUTOTEST_SAVE 1
#endif
#ifndef AUTOTEST_BROADCAST
#define AUTOTEST_BROADCAST 0
#endif
#ifndef AUTOTEST_MOTORS
#define AUTOTEST_MOTORS 1
#endif

#if AUTOTEST_ROUNDS < 1 || AUTOTEST_ROUNDS > 16
#error "AUTOTEST_ROUNDS must be between 1 and 16"
#endif

/* Space for the header, one bounded row per round and a final summary. */
enum { AUTOTEST_REPORT_BYTES = 224 + 126 * AUTOTEST_ROUNDS, AUTOTEST_HZ = 10 };

typedef struct {
    char report[AUTOTEST_REPORT_BYTES];
    uint16_t length;
    uint8_t round, phase, index, wait;
    uint8_t failed_rounds, checked_rounds;
#if AUTOTEST_BROADCAST
    uint32_t crc, random;
    uint16_t transfer_id, offset;
    bool begin;
#endif
} autotest_t;

/** Call once, then step once per 100 ms. Each robot owns its own state. */
void autotest_init(autotest_t *test);
void autotest_step(autotest_t *test);

#endif
