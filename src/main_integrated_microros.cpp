/*
 * Teensy 4.1: 4 IMUs + 6 servos over micro-ROS serial.
 * Build: pio run -e teensy41_eth --project-conf platformio_integrated.ini --target upload
 */

#include <micro_ros_platformio.h>

#include <Arduino.h>
#include <Wire.h>
#include <geometry_msgs/msg/accel.h>
#include <geometry_msgs/msg/quaternion.h>
#include <geometry_msgs/msg/vector3.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <read_LSM6DSV16X.h>
#include <rmw_microros/rmw_microros.h>
#include <servo_cfg.h>
#include <std_msgs/msg/float64_multi_array.h>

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

static const uint32_t I2C_CLOCK_HZ = 400000;
static const uint32_t SERIAL_BAUD = 115200;
static const uint8_t NUM_IMUS = 4;
static const uint8_t TIP_IMU_INDEX = 3;
static const uint16_t PIN_LED = 13;

LSM6DSV16XSensor imu_1(&Wire1, LSM6DSV16X_I2C_ADD_L);
LSM6DSV16XSensor imu_2(&Wire1, LSM6DSV16X_I2C_ADD_H);
LSM6DSV16XSensor imu_3(&Wire, LSM6DSV16X_I2C_ADD_L);
LSM6DSV16XSensor imu_4(&Wire, LSM6DSV16X_I2C_ADD_H);

struct ImuSlot {
  LSM6DSV16XSensor *sensor;
  bool ready;
  bool use_fusion;
};

ImuSlot imus[NUM_IMUS] = {
  {&imu_1, false, false},
  {&imu_2, false, false},
  {&imu_3, false, false},
  {&imu_4, false, true},
};

rcl_publisher_t publisher_IMU[NUM_IMUS];
rcl_publisher_t publisher_tip_rotation;
rcl_publisher_t servo_state_publisher;
rcl_publisher_t servo_state_6_publisher;
rcl_subscription_t servo_cmd_subscriber;
rcl_subscription_t servo_cmd_6_subscriber;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;
rcl_timer_t loop_timer;

geometry_msgs__msg__Accel accel_msg[NUM_IMUS];
geometry_msgs__msg__Quaternion tip_quat_msg;
geometry_msgs__msg__Vector3 servo_state_msg;
geometry_msgs__msg__Vector3 servo_cmd_msg;
std_msgs__msg__Float64MultiArray servo_state_6_msg;
std_msgs__msg__Float64MultiArray servo_cmd_6_msg;

static double servo_state_6_data[NUM_MOTORS];
static double servo_cmd_6_data[NUM_MOTORS];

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

void init_servo_array_msg(std_msgs__msg__Float64MultiArray *msg, double *storage) {
  msg->data.data = storage;
  msg->data.size = NUM_MOTORS;
  msg->data.capacity = NUM_MOTORS;
}

void start_buses() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  Wire1.begin();
  Wire1.setClock(I2C_CLOCK_HZ);
}

uint8_t init_imus() {
  uint8_t ready_count = 0;

  for (uint8_t i = 0; i < NUM_IMUS; i++) {
    if (imus[i].use_fusion) {
      imus[i].ready = setup_LSM6DSV16X(*imus[i].sensor);
    } else {
      imus[i].ready = setup_LSM6DSV16X_basic(*imus[i].sensor);
    }

    if (imus[i].ready) {
      ready_count++;
    }
    delay(20);
  }

  return ready_count;
}

void center_servos() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    motors[i]->set_pulse_length(CENTER_SERVO_US);
  }
}

void setup_microros_entities() {
  const char *suffix[NUM_IMUS] = {"1", "2", "3", "4"};
  char topic_name[32];

  init_servo_array_msg(&servo_state_6_msg, servo_state_6_data);
  init_servo_array_msg(&servo_cmd_6_msg, servo_cmd_6_data);

  for (uint8_t i = 0; i < NUM_IMUS; i++) {
    snprintf(topic_name, sizeof(topic_name), "imu_data_%s", suffix[i]);
    RCCHECK(rclc_publisher_init_default(
      &publisher_IMU[i], &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Accel), topic_name));
  }

  RCCHECK(rclc_publisher_init_default(
    &publisher_tip_rotation, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Quaternion),
    "imu_rotation_data_4"));

  RCCHECK(rclc_publisher_init_default(
    &servo_state_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "servo_state_us"));

  RCCHECK(rclc_publisher_init_default(
    &servo_state_6_publisher, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
    "servo_state_6"));

  RCCHECK(rclc_subscription_init_default(
    &servo_cmd_subscriber, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
    "servo_cmd_us"));

  RCCHECK(rclc_subscription_init_default(
    &servo_cmd_6_subscriber, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
    "servo_cmd_6"));
}

void publish_imu_accel(uint8_t index) {
  if (!imus[index].ready) {
    return;
  }

  int32_t accel[3] = {0};
  int32_t angrate[3] = {0};
  read_imu(*imus[index].sensor, accel, angrate);

  accel_msg[index].linear.x = accel[0];
  accel_msg[index].linear.y = accel[1];
  accel_msg[index].linear.z = accel[2];
  accel_msg[index].angular.x = angrate[0];
  accel_msg[index].angular.y = angrate[1];
  accel_msg[index].angular.z = angrate[2];

  RCSOFTCHECK(rcl_publish(&publisher_IMU[index], &accel_msg[index], NULL));
}

void publish_tip_rotation() {
  if (!imus[TIP_IMU_INDEX].ready || !imus[TIP_IMU_INDEX].use_fusion) {
    return;
  }

  float quaternions[4] = {0};
  float gyroscope_bias[3] = {0};
  float gravity_vector[3] = {0};

  read_imu_game_rotation_vector(
    *imus[TIP_IMU_INDEX].sensor, quaternions, gyroscope_bias, gravity_vector);

  tip_quat_msg.x = quaternions[0];
  tip_quat_msg.y = quaternions[1];
  tip_quat_msg.z = quaternions[2];
  tip_quat_msg.w = quaternions[3];

  RCSOFTCHECK(rcl_publish(&publisher_tip_rotation, &tip_quat_msg, NULL));
}

void publish_servo_state() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    servo_state_6_data[i] = static_cast<double>(motors[i]->get_pulse_length_us());
  }

  // Legacy 3-motor topic uses pins 2, 4, 6 (motor indices 1, 3, 5).
  servo_state_msg.x = servo_state_6_data[1];
  servo_state_msg.y = servo_state_6_data[3];
  servo_state_msg.z = servo_state_6_data[5];

  RCSOFTCHECK(rcl_publish(&servo_state_publisher, &servo_state_msg, NULL));
  RCSOFTCHECK(rcl_publish(&servo_state_6_publisher, &servo_state_6_msg, NULL));
}

void apply_servo_commands() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    motors[i]->set_pulse_length(static_cast<int>(servo_cmd_6_data[i]));
  }
}

void servo_cmd_callback(const void *msg_in) {
  const geometry_msgs__msg__Vector3 *msg =
    static_cast<const geometry_msgs__msg__Vector3 *>(msg_in);

  servo_cmd_6_data[1] = msg->x;
  servo_cmd_6_data[3] = msg->y;
  servo_cmd_6_data[5] = msg->z;
  apply_servo_commands();
}

void servo_cmd_6_callback(const void *msg_in) {
  const std_msgs__msg__Float64MultiArray *msg =
    static_cast<const std_msgs__msg__Float64MultiArray *>(msg_in);

  const size_t count = msg->data.size < NUM_MOTORS ? msg->data.size : NUM_MOTORS;
  for (size_t i = 0; i < count; i++) {
    servo_cmd_6_data[i] = msg->data.data[i];
  }
  apply_servo_commands();
}

void loop_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (timer == NULL) {
    return;
  }

  for (uint8_t i = 0; i < NUM_IMUS; i++) {
    publish_imu_accel(i);
  }
  publish_tip_rotation();
  publish_servo_state();
}

void blink_ready_count(uint8_t count) {
  for (uint8_t i = 0; i < count; i++) {
    digitalWrite(PIN_LED, HIGH);
    delay(120);
    digitalWrite(PIN_LED, LOW);
    delay(120);
  }
  delay(300);
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);

  Serial.begin(SERIAL_BAUD);
  init_all_servos();
  center_servos();
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    servo_cmd_6_data[i] = CENTER_SERVO_US;
  }

  start_buses();
  delay(100);
  const uint8_t ready_count = init_imus();

  set_microros_serial_transports(Serial);
  wait_for_agent();

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "continuum_integrated_node", "teensy_hub", &support));
  setup_microros_entities();

  RCCHECK(rclc_timer_init_default(
    &loop_timer, &support, RCL_MS_TO_NS(20), loop_timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &loop_timer));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &servo_cmd_subscriber, &servo_cmd_msg, &servo_cmd_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &servo_cmd_6_subscriber, &servo_cmd_6_msg, &servo_cmd_6_callback, ON_NEW_DATA));

  blink_ready_count(ready_count);
  digitalWrite(PIN_LED, LOW);
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20)));
}
