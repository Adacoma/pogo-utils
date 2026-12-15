/* Isolated control test platform. No SDK or robot/simulator execution is needed. */
#ifndef SSR_TEST_POGOBASE_H
#define SSR_TEST_POGOBASE_H
#include <stdint.h>
#include <stdbool.h>
/* Minimal application lifecycle for control fixtures that include an example. */
#define DECLARE_USERDATA(type) extern type *mydata
#define REGISTER_USERDATA(type) type *mydata
#define SET_CALLBACK(name, fn)
#define pogobot_init() ((void)0)
#define pogobot_start(...) ((void)0)
extern int main_loop_hz, max_nb_processed_msg_per_tick, percent_msgs_sent_per_ticks;
extern int error_codes_led_idx;
typedef struct {
    struct { uint16_t payload_length; uint8_t _receiver_ir_index; } header;
    uint8_t payload[128];
} message_t;
extern void (*msg_rx_fn)(message_t *);
extern void (*msg_tx_fn)(void);
extern uint32_t test_robot_time;
static inline uint32_t current_time_milliseconds(void) { return test_robot_time; }
uint16_t pogobot_helper_getid(void);
int16_t pogobot_helper_getRandSeed(void);
int16_t pogobot_photosensors_read(uint8_t index);
void pogobot_led_setColor(uint8_t r, uint8_t g, uint8_t b);
void pogobot_led_setColors(uint8_t r, uint8_t g, uint8_t b, uint8_t index);
void pogobot_infrared_set_power(uint8_t power);
bool pogobot_infrared_sendShortMessage_omni(uint8_t *data, uint16_t size);
typedef enum { motorL = 0, motorR = 1 } motor_id;
enum { motorStop = 0, motorHalf = 512, motorFull = 1023 };
enum { ir_front = 0, ir_back = 2 };
void pogobot_motor_set(motor_id motor, uint16_t power);
void pogobot_motor_dir_set(motor_id motor, uint8_t direction);
int8_t pogobot_motor_dir_mem_get(uint8_t *directions);
uint8_t pogobot_motor_power_mem_get(uint16_t *powers);
#endif
