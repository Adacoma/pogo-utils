/**
 * @file main.c
 * @brief Random straight runs and timed swing turns with magnetometer PID and active walls.
 *
 * The application picks phases and headings. The same coordinator as
 * go_straight owns the motors and can preempt either phase to avoid a wall.
 */
#include "pogobase.h"
#include "pogo-utils/heading_sample_magnetometer.h"
#include "pogo-utils/kinematics.h"
#include "pogo-utils/magnetometer_calibration_flash.h"
#include <string.h>

#ifndef RUN_AND_TUMBLE_ENABLE_BACKWARD_DIR
#define RUN_AND_TUMBLE_ENABLE_BACKWARD_DIR 1
#endif
#ifndef RUN_AND_TUMBLE_BACKWARD_DIR_PERCENT
#define RUN_AND_TUMBLE_BACKWARD_DIR_PERCENT 50u
#endif

/* Runs allow time to travel on one heading. Tumbles use the original Pogosim
 * example's one-wheel turn at a bounded fraction of the calibrated power. */
static uint32_t run_duration_min = 1500u;
static uint32_t run_duration_max = 3500u;
static uint32_t tumble_duration_min = 350u;
static uint32_t tumble_duration_max = 850u;
static float tumble_power_ratio = 0.65f;
static bool enable_backward_dir = RUN_AND_TUMBLE_ENABLE_BACKWARD_DIR;
static uint32_t backward_dir_percent = RUN_AND_TUMBLE_BACKWARD_DIR_PERCENT;

enum { WARMING, ACTIVE, RECOVERING, FATAL };
enum { RUN, TUMBLE, SETTLE };

typedef struct {
    ddk_t drive;
    magnetometer_heading_detection_t heading;
    uint32_t reference_id;
    uint32_t rng;
    uint32_t wait_since_ms; /* Start of the startup or recovery wait. */
    uint32_t last_step_ms;
    uint32_t remaining_ms; /* Time left in the current run or tumble. */
    uint8_t lifecycle;
    uint8_t motion_phase;
    uint8_t settled_samples; /* Fresh samples acquired with the turn motors stopped. */
    int8_t tumble_sign; /* Turn direction in the reported heading convention. */
    bool backward;
    bool phase_applied; /* The last motor command belonged to this phase. */
} USERDATA;

DECLARE_USERDATA(USERDATA);
REGISTER_USERDATA(USERDATA);

static uint32_t random_word(void) {
    /* A separate xorshift stream for each robot, independent of wall turns. */
    uint32_t x = mydata->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    mydata->rng = x;
    return x;
}

static bool duration_range_valid(uint32_t min_ms, uint32_t max_ms) {
    return min_ms > 0u && min_ms <= max_ms && max_ms < POGO_HEADING_HALF_TIME_RANGE;
}

static void start_run(bool choose_direction) {
    mydata->motion_phase = RUN;
    /* Draw once for each run after a tumble. Startup and escape runs pass
     * false to begin forward regardless of the configured probability. */
    mydata->backward = choose_direction && enable_backward_dir &&
        random_word() % 100u < backward_dir_percent;
    mydata->remaining_ms = run_duration_min +
        random_word() % (run_duration_max - run_duration_min + 1u);
}

static void advance_phase(uint32_t elapsed_ms) {
    if (elapsed_ms < mydata->remaining_ms) {
        mydata->remaining_ms -= elapsed_ms;
    } else if (mydata->motion_phase == TUMBLE) {
        mydata->motion_phase = SETTLE;
        mydata->settled_samples = 0;
    } else {
        mydata->motion_phase = TUMBLE;
        mydata->backward = false;
        mydata->tumble_sign = (random_word() & 1u) ? 1 : -1;
        mydata->remaining_ms = tumble_duration_min +
            random_word() % (tumble_duration_max - tumble_duration_min + 1u);
    }
}

static void receive(message_t *message) {
    if (mydata->lifecycle == ACTIVE)
        (void)diff_drive_kin_process_message(&mydata->drive, message);
}

static void startup_failed(void) {
    calibrated_motors_stop(&mydata->drive.motors);
    mydata->lifecycle = FATAL;
    pogobot_led_setColor(255, 0, 255);
}

void user_init(void) {
    memset(mydata, 0, sizeof(*mydata));
    calibrated_motors_stop(NULL);
    main_loop_hz = 20;
    max_nb_processed_msg_per_tick = 3;
    percent_msgs_sent_per_ticks = 0;
    msg_rx_fn = receive;
    msg_tx_fn = NULL;
    error_codes_led_idx = 3;

    magnetometer_heading_detection_init(&mydata->heading);
    magnetometer_calibration_metadata_t calibration;
    if (!duration_range_valid(run_duration_min, run_duration_max) ||
        !duration_range_valid(tumble_duration_min, tumble_duration_max) ||
        backward_dir_percent > 100u ||
        magnetometer_calibration_flash_load(&mydata->heading, &calibration) !=
            MAGNETOMETER_CALIBRATION_FLASH_OK) {
        startup_failed();
        return;
    }
    mydata->reference_id = calibration.calibration_id;
    uint32_t seed = (uint16_t)pogobot_helper_getRandSeed();
    mydata->rng = ((seed << 16) | (uint16_t)pogobot_helper_getid()) ^ UINT32_C(0x9e3779b9);
    if (mydata->rng == 0u)
        mydata->rng = 1u;

    ddk_config_t config;
    diff_drive_kin_config_default(&config);
    config.heading_ccw_sign = calibration.heading_ccw_sign_valid ?
        calibration.heading_ccw_sign : 1;
    /* NULL loads persistent motor calibration. Use the same PID and active
     * wall defaults as go_straight_simple. The mission only reads flash. */
    if (!isfinite(tumble_power_ratio) || tumble_power_ratio <= config.stop_epsilon ||
        tumble_power_ratio > 1.0f ||
        !diff_drive_kin_init(&mydata->drive, &config, NULL, mydata->rng)) {
        startup_failed();
        return;
    }
    mydata->wait_since_ms = (uint32_t)current_time_milliseconds();
    pogobot_led_setColor(255, 128, 0);
}

void user_step(void) {
    if (mydata->lifecycle == FATAL)
        return;

    ddk_t *drive = &mydata->drive;
    uint32_t now = (uint32_t)current_time_milliseconds();
    uint32_t age_limit = diff_drive_kin_heading_age_limit(drive);
    if (mydata->heading.heading_valid && now - mydata->heading.last_heading_ms > age_limit)
        magnetometer_heading_detection_reset_filter(&mydata->heading);
    (void)magnetometer_heading_detection_update(&mydata->heading);
    now = (uint32_t)current_time_milliseconds();
    heading_sample_t sample = heading_sample_from_magnetometer(
        &mydata->heading, mydata->reference_id, now, true);
    bool usable = heading_sample_is_usable(&sample, now, age_limit);

    if (mydata->lifecycle != ACTIVE) {
        uint32_t waited = now - mydata->wait_since_ms;
        if (usable && drive->fault == DDK_FAULT_NONE &&
            (mydata->lifecycle == WARMING || waited >= 500u)) {
            start_run(false); /* Begin forward after acquiring a fresh heading. */
            mydata->phase_applied = false;
            mydata->lifecycle = ACTIVE;
        } else {
            if (mydata->lifecycle == WARMING && waited >= 3000u)
                startup_failed();
            return;
        }
    }

    /* Credit only intervals commanded by the run/tumble policy with a usable
     * heading. Bound credit after a scheduling delay to two nominal ticks. */
    uint32_t elapsed = now - mydata->last_step_ms;
    mydata->last_step_ms = now;
    if (mydata->phase_applied && usable) {
        if (mydata->motion_phase != SETTLE) {
            advance_phase(elapsed > 100u ? 100u : elapsed);
        } else if (heading_time_is_newer(sample.sample_ms, drive->heading.sample_ms) &&
                   ++mydata->settled_samples >= MAGNETOMETER_HEADING_WINDOW) {
            /* Relatch from a window filled after the stop. This prevents a
             * delayed tumble heading from making the wheels steer back. */
            heading_pid_clear_target(&drive->pid);
            start_run(true);
        }
    }

    /* The wall planner looks ahead. Rear IR evidence is enough to give up a
     * backward run; switching forward still leaves wall arbitration active. */
    if (mydata->backward && wall_avoidance_magnetometer_face_active(&drive->wa, ir_back, now))
        mydata->backward = false;

    ddk_command_t command = { .mode = DDK_MOTION_FORWARD,
        .forward_ratio = (float)motorHalf / (float)motorFull, .dtheta_rad = 0.0f };
    ddk_behavior_t expected = DDK_BEHAVIOR_NORMAL;
    if (mydata->motion_phase == TUMBLE) {
        command.mode = DDK_MOTION_SWING_TURN;
        command.forward_ratio = tumble_power_ratio;
        command.dtheta_rad = (float)mydata->tumble_sign;
        expected = DDK_BEHAVIOR_SWING_TURN;
    } else if (mydata->motion_phase == SETTLE) {
        command.mode = DDK_MOTION_PAUSE;
        command.forward_ratio = 0.0f;
        expected = DDK_BEHAVIOR_STOPPED;
    } else if (mydata->backward) {
        command.mode = DDK_MOTION_REVERSE_HOLD;
        expected = DDK_BEHAVIOR_REVERSE;
    }

    /* Pass unavailable samples through so the wall watchdog keeps running. */
    ddk_behavior_t behavior = diff_drive_kin_step_command(drive, &command, &sample, now);
    mydata->phase_applied = behavior == expected;
    if (mydata->motion_phase == SETTLE && !mydata->phase_applied)
        mydata->settled_samples = 0;
    if (behavior == DDK_BEHAVIOR_FAULT) {
        diff_drive_kin_reset(drive);
        magnetometer_heading_detection_reset_filter(&mydata->heading);
        mydata->lifecycle = RECOVERING;
        mydata->wait_since_ms = now;
        pogobot_led_setColor(255, 128, 0);
    } else if (diff_drive_kin_is_avoiding(drive)) {
        /* Finish a run forward after the planner has turned away from a wall. */
        mydata->backward = false;
        if (behavior == DDK_BEHAVIOR_COMMITTING && mydata->motion_phase != RUN) {
            /* The wall turn replaces the tumble. Keep the planner's fresh
             * escape heading and begin a forward run after its commit. */
            start_run(false);
        }
        pogobot_led_setColor(0, 0, 255);
    } else if (behavior == DDK_BEHAVIOR_SWING_TURN) {
        pogobot_led_setColor(255, 0, 0);
    } else if (mydata->phase_applied && mydata->motion_phase == RUN) {
        pogobot_led_setColor(0, 255, mydata->backward ? 255 : 0);
    } else {
        pogobot_led_setColor(255, 128, 0);
    }
}

#ifdef SIMULATOR
static void global_setup(void) {
    init_from_configuration(run_duration_min);
    init_from_configuration(run_duration_max);
    init_from_configuration(tumble_duration_min);
    init_from_configuration(tumble_duration_max);
    init_from_configuration(tumble_power_ratio);
    init_from_configuration(enable_backward_dir);
    init_from_configuration(backward_dir_percent);
}
#endif

int main(void) {
    pogobot_init();
    pogobot_start(user_init, user_step);
    pogobot_start(default_walls_user_init, default_walls_user_step, "walls");
    SET_CALLBACK(callback_global_setup, global_setup);
    return 0;
}
