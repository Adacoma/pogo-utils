/* Host fixture for the autotest runner's native sensor and IR calls. */
#ifndef AUTOTEST_TEST_POGOBASE_H
#define AUTOTEST_TEST_POGOBASE_H

#include "pogobot.h"

#define SIMULATOR
#define MAX_PAYLOAD_SIZE_BYTES 382
typedef enum { motorL, motorR, motorB } motor_id;
enum { motorStop = 0, motorFull = 1023, p_B = 0, p_FL = 1, p_FR = 2 };

uint16_t pogobot_helper_getid(void);
void pogobot_motor_set(motor_id motor, uint16_t power);
void pogobot_led_setColor(uint8_t red, uint8_t green, uint8_t blue);
void pogobot_led_setColors(uint8_t red, uint8_t green, uint8_t blue, uint8_t index);
void pogobot_imu_read(float *acc, float *gyro);
int16_t pogobot_battery_voltage_read(void);
int16_t pogobot_photosensors_read(uint8_t sensor);
uint32_t pogobot_infrared_sendLongMessage_omniGen(uint8_t *packet, uint16_t length);
void pogobot_infrared_set_power(uint8_t power);

#endif
