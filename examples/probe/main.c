/** Stationary IR capture with a UART shell on Pogobot and stdin on Pogosim. */
#include "pogobase.h"
#include "capture.h"

#include <stdio.h>
#include <string.h>

#ifdef REAL_ROBOT
#include "uart.h"
#else
#include "protocol.h"
#include <errno.h>
#include <sys/select.h>
#include <unistd.h>
#ifdef PROBE_AUTOTEST_DEMO
#include "../autotest/runner.h"
#endif
#endif

typedef struct {
    probe_capture_t capture;
    bool receiving;
#ifndef REAL_ROBOT
#ifdef PROBE_AUTOTEST_DEMO
    autotest_t autotest;
#else
    uint8_t demo_phase;
#endif
#endif
} USERDATA;
DECLARE_USERDATA(USERDATA);
REGISTER_USERDATA(USERDATA);

/* UART or stdin belongs to the process. In simulation the first probe owns it. */
static char command[64];
static unsigned command_length;
static bool invalid_line;
static bool after_cr;
#ifndef REAL_ROBOT
static bool console_assigned, stdin_closed;
static uint16_t console_robot;
#endif

static void receive(message_t *message) {
    /* Short IR messages do not carry a sender ID. The SDK's long user
     * packets carry one in the header, independently of the payload format. */
    if (!mydata->receiving || message->header._packet_type != ir_t_user ||
        message->header.payload_length > sizeof(message->payload)) return;
    probe_capture_receive(&mydata->capture, message->header._sender_id,
                          message->payload, message->header.payload_length);
}

static void prompt(void) {
#ifdef REAL_ROBOT
    printf("probe[%u]> ", (unsigned)pogobot_helper_getid());
#else
    /* Pogosim sends complete printed lines to its console logger. */
    printf("probe[%u]>\n", (unsigned)pogobot_helper_getid());
#endif
}

static void execute(const char *line) {
    if (strcmp(line, "help") == 0) {
        puts("help | rx on | rx off | status | save [name.json] | clear YES | format YES");
    } else if (strcmp(line, "rx on") == 0 || strcmp(line, "rx off") == 0) {
        mydata->receiving = strcmp(line, "rx on") == 0;
        puts(mydata->receiving ? "Reception enabled" : "Reception disabled");
    } else if (strcmp(line, "status") == 0) {
        printf("rx=%s records=%u/%u reserved=%u/%u dropped=%lu\n",
               mydata->receiving ? "on" : "off", (unsigned)mydata->capture.count,
               (unsigned)PROBE_MAX_RECORDS, (unsigned)mydata->capture.used,
               (unsigned)PROBE_DATA_BYTES, (unsigned long)mydata->capture.dropped);
    } else if (strcmp(line, "save") == 0 || strncmp(line, "save ", 5) == 0) {
        const char *name = line[4] == '\0' ? "probe.json" : line + 5;
        uint8_t id;
        probe_capture_t *capture = &mydata->capture;
        /* Shell and reception share the same thread. Both JSON passes see the
         * same capture, even if a packet arrives in the hardware FIFO. */
        pogo_flash_file_status_t status = probe_capture_save(capture, name, &id);
        if (status == POGO_FLASH_FILE_OK) printf("Saved %s at ID %u\n", name, (unsigned)id);
        else printf("Save failed (%s)\n", pogo_flash_file_status_string(status));
    } else if (strcmp(line, "clear YES") == 0) {
        probe_capture_clear(&mydata->capture);
        puts("Capture cleared");
    } else if (strcmp(line, "format YES") == 0) {
        pogo_flash_file_status_t status = pogo_flash_file_format();
        printf("Format %s (%s)\n", status == POGO_FLASH_FILE_OK ? "complete" : "failed",
               pogo_flash_file_status_string(status));
    } else if (line[0] != '\0') {
        puts("Unknown command. Type help.");
    }
}

static void feed_command(char byte) {
    if (byte == '\n' && after_cr) {
        after_cr = false;
        return;
    }
    after_cr = byte == '\r';
    if (after_cr || byte == '\n') {
#ifdef REAL_ROBOT
        putchar('\n');
#endif
        command[command_length] = '\0';
        if (invalid_line) puts("Invalid or too long command");
        else execute(command);
        command_length = 0;
        invalid_line = false;
        prompt();
    } else if (!invalid_line) {
        if (byte == '\b' || byte == '\x7f') {
            if (command_length != 0) {
                --command_length;
#ifdef REAL_ROBOT
                fputs("\b \b", stdout);
#endif
            }
        } else if ((unsigned char)byte >= 32u && (unsigned char)byte <= 126u &&
                   command_length < sizeof(command) - 1u) {
            command[command_length++] = byte;
#ifdef REAL_ROBOT
            putchar(byte);
#endif
        } else {
            invalid_line = true; /* Discard the whole line on overflow or NUL. */
        }
    }
}

static void stop_motors(void) {
    pogobot_motor_set(motorL, motorStop);
    pogobot_motor_set(motorR, motorStop);
    pogobot_motor_set(motorB, motorStop);
}

static void probe_init(void) {
    stop_motors();
    probe_capture_clear(&mydata->capture);
    mydata->receiving = true;
#ifndef REAL_ROBOT
    main_loop_hz = 50;
    max_nb_processed_msg_per_tick = 32;
    msg_tx_fn = NULL;
    msg_rx_fn = receive;
    if (console_assigned) return;
    console_assigned = true;
    console_robot = pogobot_helper_getid();
#endif
    puts("Type help for probe commands.");
    prompt();
}

#ifndef REAL_ROBOT
static void probe_step(void) {
    if (pogobot_helper_getid() != console_robot || stdin_closed) return;
    for (unsigned i = 0; i < sizeof(command); ++i) {
        fd_set input;
        FD_ZERO(&input);
        FD_SET(STDIN_FILENO, &input);
        struct timeval timeout = {0, 0};
        if (select(STDIN_FILENO + 1, &input, NULL, NULL, &timeout) <= 0) break;
        char byte;
        ssize_t count = read(STDIN_FILENO, &byte, 1);
        if (count < 0 && (errno == EINTR || errno == EAGAIN)) break;
        if (count != 1) {
            stdin_closed = true;
            break;
        }
        feed_command(byte);
    }
}

#ifdef PROBE_AUTOTEST_DEMO
static void demo_init(void) {
    main_loop_hz = AUTOTEST_HZ;
    msg_rx_fn = NULL;
    msg_tx_fn = NULL;
    autotest_init(&mydata->autotest);
}

static void demo_step(void) {
    autotest_step(&mydata->autotest);
}
#else
/* Optional simulator senders send the same tiny file from distinct SDK IDs.
 * The matching scenario uses one probe and two stationary senders. */
static void demo_init(void) {
    stop_motors();
    main_loop_hz = 5;
    msg_rx_fn = NULL;
    msg_tx_fn = NULL;
    mydata->demo_phase = 0;
    pogobot_infrared_set_power(3);
}

static void demo_step(void) {
    uint8_t phase = mydata->demo_phase;
    if (phase >= 4) return;
    ++mydata->demo_phase;
    if (phase == 0) return; /* All robots initialize before the first send. */

    uint8_t file[] = "probe demo\n";
    uint8_t packet[PROBE_FILE_BEGIN_BYTES + 8];
    uint16_t length;
    if (phase == 1) {
        probe_file_begin(packet, 1, sizeof(file) - 1u, probe_crc32(file, sizeof(file) - 1u));
        memcpy(packet + PROBE_FILE_BEGIN_BYTES, "demo.txt", 8u);
        length = PROBE_FILE_BEGIN_BYTES + 8u;
    } else {
        uint16_t offset = phase == 2 ? 0u : 5u;
        uint16_t count = phase == 2 ? 5u : sizeof(file) - 1u - offset;
        probe_file_chunk(packet, 1, offset);
        memcpy(packet + PROBE_FILE_CHUNK_BYTES, file + offset, count);
        length = PROBE_FILE_CHUNK_BYTES + count;
    }
    pogobot_infrared_sendLongMessage_omniGen(packet, length);
}
#endif
#endif

int main(void) {
    pogobot_init();
#ifdef REAL_ROBOT
    /* Like flash_file, use a cooperative console loop. Verified flash writes
     * can take longer than a regular motion controller's step deadline. */
    probe_init();
    message_t message;
    for (;;) {
        if (uart_read_nonblock()) feed_command((char)uart_read());
        pogobot_infrared_update();
        for (unsigned i = 0; i < 32 && pogobot_infrared_message_available(); ++i) {
            pogobot_infrared_recover_next_message(&message);
            receive(&message);
        }
    }
#else
    pogobot_start(probe_init, probe_step);
    pogobot_start(demo_init, demo_step, "senders");
#endif
    return 0;
}
