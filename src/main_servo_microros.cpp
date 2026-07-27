/*
 * micro-ROS serial servo integration test (3 DS20 servos).
 *
 * Topics:
 * - Sub: /teensy_hub/servo_cmd_us   (geometry_msgs/Vector3, pulse widths in microseconds)
 * - Pub: /teensy_hub/servo_state_us (geometry_msgs/Vector3, commanded pulse widths)
 *
 * Build: pio run -e teensy41_eth --project-conf platformio_servo.ini --target upload
 */

#include <micro_ros_platformio.h>

#include <Arduino.h>
#include <geometry_msgs/msg/vector3.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <servo_cfg.h>

static const uint32_t SERIAL_BAUD = 115200;
static const uint16_t PIN_LED = 13;

rcl_publisher_t state_publisher;
rcl_subscription_t cmd_subscriber;
rcl_timer_t state_timer;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

geometry_msgs__msg__Vector3 state_msg;
geometry_msgs__msg__Vector3 cmd_msg;

#define RCCHECK(fn)                          \
  {                                          \
    rcl_ret_t temp_rc = fn;                  \
    if ((temp_rc != RCL_RET_OK)) {           \
      error_loop();                          \
    }                                        \
  }

#define RCSOFTCHECK(fn)                      \
  {                                          \
    rcl_ret_t temp_rc = fn;                  \
    if ((temp_rc != RCL_RET_OK)) {           \
    }                                        \
  }

void error_loop() {
  while (1) {
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    delay(80);
  }
}

void wait_for_agent() {
  while (RMW_RET_OK != rmw_uros_ping_agent(200, 2)) {
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    delay(200);
  }
}

void servo_cmd_callback(const void *msg_in) {
  const geometry_msgs__msg__Vector3 *msg = static_cast<const geometry_msgs__msg__Vector3 *>(msg_in);
  motors[0]->set_pulse_length(static_cast<int>(msg->x));
  motors[1]->set_pulse_length(static_cast<int>(msg->y));
  motors[2]->set_pulse_length(static_cast<int>(msg->z));
}

void state_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (timer == NULL) {
    return;
  }

  state_msg.x = motors[0]->get_pulse_length_us();
  state_msg.y = motors[1]->get_pulse_length_us();
  state_msg.z = motors[2]->get_pulse_length_us();
  RCSOFTCHECK(rcl_publish(&state_publisher, &state_msg, NULL));
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  Serial.begin(SERIAL_BAUD);
  init_all_servos();
  motors[0]->set_pulse_length(CENTER_SERVO_US);
  motors[1]->set_pulse_length(CENTER_SERVO_US);
  motors[2]->set_pulse_length(CENTER_SERVO_US);
  set_microros_serial_transports(Serial);
  wait_for_agent();

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "teensy_servo_node", "teensy_hub", &support));

  RCCHECK(rclc_publisher_init_default(
    &state_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "servo_state_us"));

  RCCHECK(rclc_subscription_init_default(
    &cmd_subscriber, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "servo_cmd_us"));

  RCCHECK(rclc_timer_init_default(
    &state_timer, &support, RCL_MS_TO_NS(50), state_timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &cmd_subscriber, &cmd_msg, &servo_cmd_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &state_timer));

  digitalWrite(PIN_LED, LOW);
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20)));
}
