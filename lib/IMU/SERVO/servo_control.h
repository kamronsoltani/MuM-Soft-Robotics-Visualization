#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <Arduino.h>

class ServoControl {
public:
  ServoControl(uint8_t servo_pin, int min_servo_us, int max_servo_us);
  ServoControl(uint8_t servo_pin, int min_servo_us, int max_servo_us, int pwm_resolution,
               int pwm_frequency);

  static void init_pwm_board(int pwm_resolution, int pwm_frequency);
  void begin();
  bool set_pwm_ticks(long ticks);
  bool set_pulse_length(int pulse_length_us);
  int get_pulse_length_us() const;

private:
  void configure_ticks();
  long map_(long x, long in_min, long in_max, long out_min, long out_max);

  bool hardware_ready = false;

  uint8_t servo_pin = 255;
  int min_servo_us = 900;
  int max_servo_us = 2100;
  int pwm_resolution = 15;
  int pwm_frequency = 50;
  long period_time_us = 20000;
  long min_servo_ticks = 0;
  long max_servo_ticks = 0;
  long center_servo_ticks = 0;
  long servo_ticks_set = 0;
  long servo_pulse_length_set = 15000;
};

#endif
