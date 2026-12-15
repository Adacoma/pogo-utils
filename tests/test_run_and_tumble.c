/* Exercise the example with real PID, wall arbitration and motor mapping.
 * Platform stubs supply time, IR packets, calibrated headings and motor I/O. */
#undef NDEBUG
#include <assert.h>

#define main run_and_tumble_entry
#include "examples/run_and_tumble/main.c"
#undef main

uint32_t test_robot_time;
int main_loop_hz, max_nb_processed_msg_per_tick, percent_msgs_sent_per_ticks, error_codes_led_idx;
void (*msg_rx_fn)(message_t *);
void (*msg_tx_fn)(void);
static uint16_t motor_power[2];
static uint8_t motor_dir[2];
static float angle;
static bool sensor_ok = true;

uint16_t pogobot_helper_getid(void) { return 53u; }
int16_t pogobot_helper_getRandSeed(void) { return 217; }
void pogobot_motor_set(motor_id motor, uint16_t power) { motor_power[motor] = power; }
void pogobot_motor_dir_set(motor_id motor, uint8_t direction) {
    assert(motor_dir[motor] == direction || motor_power[motor] == 0u);
    motor_dir[motor] = direction;
}
int8_t pogobot_motor_dir_mem_get(uint8_t *dir) {
    dir[0] = 0;
    dir[1] = 1;
    return 0;
}
uint8_t pogobot_motor_power_mem_get(uint16_t *power) {
    power[0] = 600;
    power[1] = 800;
    return 0;
}
void pogobot_led_setColor(uint8_t r, uint8_t g, uint8_t b) { (void)r; (void)g; (void)b; }
void pogobot_led_setColors(uint8_t r, uint8_t g, uint8_t b, uint8_t i) {
    (void)r; (void)g; (void)b; (void)i;
}

void magnetometer_heading_detection_reset_filter(magnetometer_heading_detection_t *hd) {
    hd->heading_valid = false;
    hd->window_count = 0;
}
void magnetometer_heading_detection_init(magnetometer_heading_detection_t *hd) {
    magnetometer_heading_detection_reset_filter(hd);
}
bool magnetometer_heading_detection_update(magnetometer_heading_detection_t *hd) {
    if (!sensor_ok)
        return false;
    hd->heading_valid = true;
    hd->heading_rad = angle;
    hd->last_heading_ms = test_robot_time;
    if (hd->window_count < MAGNETOMETER_HEADING_WINDOW)
        ++hd->window_count;
    return true;
}
bool magnetometer_heading_detection_get_heading(const magnetometer_heading_detection_t *hd,
                                               uint32_t now, float *value) {
    (void)now;
    *value = hd->heading_rad;
    return hd->heading_valid;
}
magnetometer_calibration_flash_status_t magnetometer_calibration_flash_load(
    magnetometer_heading_detection_t *hd, magnetometer_calibration_metadata_t *metadata) {
    (void)hd;
    *metadata = (magnetometer_calibration_metadata_t){.calibration_id = 17u,
        .heading_ccw_sign_valid = true, .heading_ccw_sign = -1};
    return MAGNETOMETER_CALIBRATION_FLASH_OK;
}

static void tick(void) { test_robot_time += 50u; user_step(); }
static void wall(uint8_t face) {
    message_t message = {.header = {.payload_length = 4, ._receiver_ir_index = face},
        .payload = {'w', 'a', 'l', 'l'}};
    msg_rx_fn(&message);
}

int main(void) {
    static USERDATA state;
    mydata = &state;
    assert(enable_backward_dir);
    /* Fixed durations make phase transitions deterministic across clock wrap. */
    run_duration_min = run_duration_max = 200u;
    tumble_duration_min = tumble_duration_max = 100u;
    test_robot_time = UINT32_MAX - 100u;
    user_init();
    for (unsigned i = 1; i < MAGNETOMETER_HEADING_WINDOW; ++i) {
        tick();
        assert(motor_power[0] == 0 && motor_power[1] == 0);
    }
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_NORMAL);
    for (unsigned i = 0; i < 4; ++i)
        tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_SWING_TURN);
    float left = state.drive.motors.left_ratio;
    float right = state.drive.motors.right_ratio;
    assert((left == 0.0f && right == tumble_power_ratio) ||
           (left == tumble_power_ratio && right == 0.0f));
    assert((state.tumble_sign > 0) == (left > 0.0f)); /* Stored heading sign is -1. */
    /* A large change in measured heading cannot make this turn hunt or reverse. */
    angle = 0.85f;
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_SWING_TURN);
    assert(state.drive.motors.left_ratio == left && state.drive.motors.right_ratio == right);
    tick();
    assert(state.motion_phase == SETTLE && state.drive.behavior == DDK_BEHAVIOR_STOPPED);
    /* Repeated snapshots do not count toward the new heading window. */
    user_step();
    assert(state.settled_samples == 0);
    angle = 1.0f;
    for (unsigned i = 1; i < MAGNETOMETER_HEADING_WINDOW; ++i) {
        tick();
        assert(motor_power[0] == 0 && motor_power[1] == 0);
    }
    tick();
    assert(state.motion_phase == RUN && state.drive.pid.target_rad == angle);

    for (unsigned i = 0; i < 150 && state.drive.behavior != DDK_BEHAVIOR_REVERSE; ++i)
        tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_REVERSE);
    angle += 0.1f;
    tick();
    /* With steering sign -1 a positive heading drift requires the right
     * wheel to reverse more slowly than the left wheel. */
    assert(state.drive.behavior == DDK_BEHAVIOR_REVERSE);
    assert(state.drive.motors.left_ratio < state.drive.motors.right_ratio);
    assert(state.drive.motors.right_ratio < 0.0f);
    assert(fabsf(state.drive.motors.left_ratio + state.drive.motors.right_ratio +
                 2.0f * motorHalf / motorFull) < 1.0e-6f);
    assert(motor_dir[motorL] == 0 && motor_dir[motorR] == 1);

    wall(ir_back);
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_NORMAL && !state.backward);
    wall(ir_front);
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_AVOIDANCE && !state.phase_applied);
    uint32_t remaining_ms = state.remaining_ms;
    wall(ir_front);
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_AVOIDANCE && state.remaining_ms == remaining_ms);

    /* A runtime wall fault goes through a stopped recovery and back to a run. */
    state.drive.fault = DDK_FAULT_AVOIDANCE;
    tick();
    assert(state.lifecycle == RECOVERING && motor_power[0] == 0 && motor_power[1] == 0);
    for (unsigned i = 0; i < 9; ++i)
        tick();
    assert(state.lifecycle == RECOVERING);
    tick();
    assert(state.lifecycle == ACTIVE && state.drive.behavior == DDK_BEHAVIOR_NORMAL);

    enable_backward_dir = false;
    for (unsigned i = 0; i < 30; ++i) {
        tick();
        assert(!state.backward && state.drive.behavior != DDK_BEHAVIOR_REVERSE);
    }

    sensor_ok = false;
    for (unsigned i = 0; i < 11; ++i)
        tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_HEADING_UNAVAILABLE);
    assert(motor_power[0] == 0 && motor_power[1] == 0);
    remaining_ms = state.remaining_ms;
    sensor_ok = true;
    for (unsigned i = 1; i < MAGNETOMETER_HEADING_WINDOW; ++i) {
        tick();
        assert(state.remaining_ms == remaining_ms);
    }
    tick();
    assert(state.lifecycle == ACTIVE && state.phase_applied);

    /* Existing clearance commands still drive both wheels equally backward. */
    heading_sample_t sample = heading_sample_make(angle, test_robot_time, state.reference_id, true);
    ddk_command_t reverse = {.mode = DDK_MOTION_REVERSE, .forward_ratio = 0.4f, .dtheta_rad = 0.1f};
    assert(diff_drive_kin_step_command(&state.drive, &reverse, &sample, test_robot_time) ==
           DDK_BEHAVIOR_REVERSE);
    assert(state.drive.motors.left_ratio == -0.4f && state.drive.motors.right_ratio == -0.4f);

    /* A large correction can reduce one wheel to zero. A front wall still
     * overrides both wheels when the requested translation is backward. */
    reverse.mode = DDK_MOTION_REVERSE_HOLD;
    reverse.forward_ratio = 0.1f;
    reverse.dtheta_rad = 1.0f;
    sample.sample_ms = (test_robot_time += 50u);
    assert(diff_drive_kin_step_command(&state.drive, &reverse, &sample, test_robot_time) ==
           DDK_BEHAVIOR_REVERSE);
    assert(state.drive.motors.left_ratio == 0.0f && state.drive.motors.right_ratio == -0.2f);
    wall(ir_front);
    assert(diff_drive_kin_step_command(&state.drive, &reverse, &sample, test_robot_time) ==
           DDK_BEHAVIOR_AVOIDANCE);
    assert(motor_power[0] == 0 && motor_power[1] == 0);

    /* A settling pause preserves rear evidence and allows the front-wall
     * maneuver to take control. The escape replaces the interrupted tumble. */
    state.motion_phase = SETTLE;
    state.phase_applied = true;
    state.settled_samples = 1u;
    wall(ir_back);
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_AVOIDANCE && state.settled_samples == 0u);
    assert(wall_avoidance_magnetometer_face_active(&state.drive.wa, ir_back, test_robot_time));
    wall(ir_front);
    tick();
    assert(state.drive.wa.phase == WA_MAGNETOMETER_TURNING);
    /* Force the planner past turn settling so we can exercise the handoff. */
    state.drive.wa.phase = WA_MAGNETOMETER_SETTLING;
    state.drive.wa.phase_started_ms = test_robot_time - state.drive.wa.config.settle_ms;
    state.drive.wa.settle_count = state.drive.wa.config.settle_samples;
    state.drive.wa.stable_count = state.drive.wa.config.stable_samples;
    tick();
    assert(state.drive.behavior == DDK_BEHAVIOR_COMMITTING);
    assert(state.motion_phase == RUN && !state.backward && !state.phase_applied);

    /* Check endpoint probabilities, the master switch and forced-forward runs. */
    enable_backward_dir = true;
    backward_dir_percent = 0u;
    start_run(true);
    assert(!state.backward);
    backward_dir_percent = 100u;
    start_run(true);
    assert(state.backward);
    start_run(false);
    assert(!state.backward);
    enable_backward_dir = false;
    start_run(true);
    assert(!state.backward);

    /* A fixed RNG stream exercises an intermediate probability reproducibly. */
    enable_backward_dir = true;
    backward_dir_percent = 20u;
    state.rng = 1u;
    unsigned backward_runs = 0;
    for (unsigned i = 0; i < 1000; ++i) {
        start_run(true);
        backward_runs += state.backward;
    }
    assert(backward_runs >= 160u && backward_runs <= 240u);

    backward_dir_percent = 101u;
    user_init();
    assert(state.lifecycle == FATAL && motor_power[0] == 0 && motor_power[1] == 0);
    return 0;
}
