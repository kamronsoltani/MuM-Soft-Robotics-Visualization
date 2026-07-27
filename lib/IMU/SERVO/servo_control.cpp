#include "servo_control.h"

namespace {
bool pwm_board_initialized = false;
int board_pwm_resolution = 15;
int board_pwm_frequency = 300;
}  // namespace

ServoControl::ServoControl(uint8_t servo_pin, int min_servo_us, int max_servo_us) {
  this->servo_pin = servo_pin;
  this->min_servo_us = min_servo_us;
  this->max_servo_us = max_servo_us;
}

ServoControl::ServoControl(uint8_t servo_pin, int min_servo_us, int max_servo_us, int pwm_resolution,
                           int pwm_frequency) {
  this->servo_pin = servo_pin;
  this->min_servo_us = min_servo_us;
  this->max_servo_us = max_servo_us;
  this->pwm_resolution = pwm_resolution;
  this->pwm_frequency = pwm_frequency;
}

void ServoControl::init_pwm_board(int pwm_resolution, int pwm_frequency) {
  if (pwm_board_initialized) {
    return;
  }

  board_pwm_resolution = pwm_resolution;
  board_pwm_frequency = pwm_frequency;
  analogWriteResolution(pwm_resolution);
  // One representative pin per FlexPWM module used by pins 1-6.
  analogWriteFrequency(2, pwm_frequency);
  analogWriteFrequency(4, pwm_frequency);
  analogWriteFrequency(1, pwm_frequency);
  pwm_board_initialized = true;
}

void ServoControl::configure_ticks() {
  period_time_us = 1000000L / pwm_frequency;
  const long max_tick = (1L << pwm_resolution) - 1L;
  min_servo_ticks = map_(min_servo_us, 0, period_time_us, 0, max_tick);
  max_servo_ticks = map_(max_servo_us, 0, period_time_us, 0, max_tick);
  center_servo_ticks = (max_servo_ticks + min_servo_ticks) / 2L;
}

void ServoControl::begin() {
  if (!pwm_board_initialized) {
    init_pwm_board(pwm_resolution, pwm_frequency);
  }

  pinMode(servo_pin, OUTPUT);
  analogWriteFrequency(servo_pin, board_pwm_frequency);
  configure_ticks();
  hardware_ready = true;
  set_pwm_ticks(center_servo_ticks);
}

bool ServoControl::set_pwm_ticks(long ticks) {
  if (!hardware_ready) {
    begin();
  }

  bool success = true;
  if (ticks < min_servo_ticks) {
    ticks = min_servo_ticks;
    success = false;
  }
  if (ticks > max_servo_ticks) {
    ticks = max_servo_ticks;
    success = false;
  }

  servo_ticks_set = ticks;
  servo_pulse_length_set =
    map_(ticks, min_servo_ticks, max_servo_ticks, min_servo_us * 10L, max_servo_us * 10L);
  analogWrite(servo_pin, ticks);
  return success;
}

bool ServoControl::set_pulse_length(int pulse_length_us) {
  if (pulse_length_us < 5000) {
    pulse_length_us *= 10;
  }
  const long max_tick = (1L << pwm_resolution) - 1L;
  const long pwm_ticks =
    map_((long)pulse_length_us, 0, period_time_us * 10L, 0, max_tick);
  return set_pwm_ticks(pwm_ticks);
}

int ServoControl::get_pulse_length_us() const {
  return static_cast<int>(servo_pulse_length_set / 10L);
}

long ServoControl::map_(long x, long in_min, long in_max, long out_min, long out_max) {
  return lround(((double)x - (double)in_min) * ((double)out_max - (double)out_min) /
                ((double)in_max - (double)in_min) + (double)out_min);
}
