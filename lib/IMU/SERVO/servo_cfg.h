#ifndef SERVO_CFG_H
#define SERVO_CFG_H

#include "servo_control.h"

constexpr uint16_t PIN_MOTOR_1 = 1;
constexpr uint16_t PIN_MOTOR_2 = 2;
constexpr uint16_t PIN_MOTOR_3 = 3;
constexpr uint16_t PIN_MOTOR_4 = 4;
constexpr uint16_t PIN_MOTOR_5 = 5;
constexpr uint16_t PIN_MOTOR_6 = 6;

constexpr uint16_t MIN_SERVO_US = 900;
constexpr uint16_t MAX_SERVO_US = 2100;
constexpr uint16_t CENTER_SERVO_US = 1500;
constexpr uint16_t PWM_RESOLUTION = 15;
constexpr uint16_t PWM_FREQUENCY = 300;
constexpr uint8_t NUM_MOTORS = 6;

extern ServoControl motor_1;
extern ServoControl motor_2;
extern ServoControl motor_3;
extern ServoControl motor_4;
extern ServoControl motor_5;
extern ServoControl motor_6;
extern ServoControl *motors[NUM_MOTORS];

void init_all_servos();

#endif
