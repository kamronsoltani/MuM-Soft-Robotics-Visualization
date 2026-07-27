#include "servo_cfg.h"

ServoControl motor_1(PIN_MOTOR_1, MIN_SERVO_US, MAX_SERVO_US, PWM_RESOLUTION, PWM_FREQUENCY);
ServoControl motor_2(PIN_MOTOR_2, MIN_SERVO_US, MAX_SERVO_US, PWM_RESOLUTION, PWM_FREQUENCY);
ServoControl motor_3(PIN_MOTOR_3, MIN_SERVO_US, MAX_SERVO_US, PWM_RESOLUTION, PWM_FREQUENCY);
ServoControl motor_4(PIN_MOTOR_4, MIN_SERVO_US, MAX_SERVO_US, PWM_RESOLUTION, PWM_FREQUENCY);
ServoControl motor_5(PIN_MOTOR_5, MIN_SERVO_US, MAX_SERVO_US, PWM_RESOLUTION, PWM_FREQUENCY);
ServoControl motor_6(PIN_MOTOR_6, MIN_SERVO_US, MAX_SERVO_US, PWM_RESOLUTION, PWM_FREQUENCY);

ServoControl *motors[NUM_MOTORS] = {
  &motor_1, &motor_2, &motor_3, &motor_4, &motor_5, &motor_6,
};

void init_all_servos() {
  ServoControl::init_pwm_board(PWM_RESOLUTION, PWM_FREQUENCY);
  // Pin 1 first in static init; re-init it last so FlexPWM stays valid.
  static const uint8_t init_order[NUM_MOTORS] = {1, 2, 3, 4, 5, 0};
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    motors[init_order[i]]->begin();
  }
}
