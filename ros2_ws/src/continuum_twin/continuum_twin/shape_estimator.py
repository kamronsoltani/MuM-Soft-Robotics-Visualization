#!/usr/bin/env python3

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Accel, Quaternion, Vector3
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

from continuum_twin.continuum_math import (
    Quat,
    ServoZero,
    ShapeState,
    Vec3,
    WORLD_UP,
    dot,
    normalize,
    quat_average,
    quat_normalize,
    quat_rotate,
    segment_kappa,
    shape_from_calibrated_quat,
    tangent_from_calibrated_quat,
)


def quat_from_axis_angle(axis: Vec3, angle: float) -> Quat:
  axis = normalize(axis)
  half = angle * 0.5
  s = math.sin(half)
  return (math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)


def quat_from_two_vectors(src: Vec3, dst: Vec3) -> Quat:
  src_n = normalize(src)
  dst_n = normalize(dst)
  d = max(-1.0, min(1.0, dot(src_n, dst_n)))
  if d > 0.999999:
    return (1.0, 0.0, 0.0, 0.0)
  if d < -0.999999:
    axis = normalize((1.0, 0.0, 0.0) if abs(src_n[0]) < 0.9 else (0.0, 1.0, 0.0))
    return quat_from_axis_angle(axis, math.pi)
  cross = (
      src_n[1] * dst_n[2] - src_n[2] * dst_n[1],
      src_n[2] * dst_n[0] - src_n[0] * dst_n[2],
      src_n[0] * dst_n[1] - src_n[1] * dst_n[0],
  )
  return quat_normalize((1.0 + d, cross[0], cross[1], cross[2]))


class AccelOrientationEstimator:
  # For IMUs without SFLP fusion (e.g. mid segment when dual mode is on).

  def __init__(self) -> None:
    self.accel_ref: Vec3 = WORLD_UP
    self.gyro_bias_mdps: Vec3 = (0.0, 0.0, 0.0)

  def set_calibration(self, accel_samples: List[Vec3], gyro_samples: List[Vec3]) -> None:
    if accel_samples:
      accum = [0.0, 0.0, 0.0]
      for sample in accel_samples:
        n = normalize(sample)
        accum[0] += n[0]
        accum[1] += n[1]
        accum[2] += n[2]
      self.accel_ref = normalize(tuple(accum))
    if gyro_samples:
      self.gyro_bias_mdps = (
          sum(g[0] for g in gyro_samples) / len(gyro_samples),
          sum(g[1] for g in gyro_samples) / len(gyro_samples),
          sum(g[2] for g in gyro_samples) / len(gyro_samples),
      )

  def tangent(self, accel_mg: Vec3) -> Vec3:
    q_delta = quat_from_two_vectors(self.accel_ref, normalize(accel_mg))
    return normalize(quat_rotate(q_delta, WORLD_UP))


class ShapeEstimator(Node):
  def __init__(self) -> None:
    super().__init__('shape_estimator')

    self.declare_parameter('robot_length_m', 0.1905)
    self.declare_parameter('use_dual_imu', False)
    self.declare_parameter('tip_imu_index', 3)
    self.declare_parameter('mid_imu_index', 1)
    self.declare_parameter('mid_imu_arc_fraction', 0.5)
    self.declare_parameter('rotation_topic', '/teensy_hub/imu_rotation_data_4')
    self.declare_parameter('accel_topic', '/teensy_hub/imu_data_4')
    self.declare_parameter('mid_accel_topic', '/teensy_hub/imu_data_2')
    self.declare_parameter('calibration_duration_sec', 3.0)
    self.declare_parameter('publish_rate_hz', 50.0)
    self.declare_parameter(
        'servo_zero_file',
        str(Path.home() / '.continuum_servo_zero.json'),
    )
    self.declare_parameter(
        'shape_zero_file',
        str(Path.home() / '.continuum_shape_zero.json'),
    )

    self.robot_length_m = float(self.get_parameter('robot_length_m').value)
    self.use_dual_imu = bool(self.get_parameter('use_dual_imu').value)
    self.mid_imu_arc_fraction = float(self.get_parameter('mid_imu_arc_fraction').value)
    self.calibration_duration = float(self.get_parameter('calibration_duration_sec').value)
    self.shape_zero_file = Path(str(self.get_parameter('shape_zero_file').value))

    rotation_topic = str(self.get_parameter('rotation_topic').value)
    accel_topic = str(self.get_parameter('accel_topic').value)
    mid_accel_topic = str(self.get_parameter('mid_accel_topic').value)

    self.q_reference: Quat = (1.0, 0.0, 0.0, 0.0)
    self.q_meas: Quat = (1.0, 0.0, 0.0, 0.0)
    self.gyro_mdps = (0.0, 0.0, 0.0)
    self.mid_accel_mg: Vec3 = (0.0, 0.0, 1000.0)
    self.mid_received = False
    self.mid_estimator = AccelOrientationEstimator()
    self.fusion_received = False
    self.calibrated = False
    self.calibration_started: Optional[float] = None
    self.calibration_quats: List[Quat] = []
    self.calibration_mid_accel: List[Vec3] = []
    self.calibration_mid_gyro: List[Vec3] = []

    self.shape_zero = ShapeState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    self._load_shape_zero()

    self.pub_shape = self.create_publisher(Float64MultiArray, '/continuum/shape/state', 10)
    self.pub_delta = self.create_publisher(Float64MultiArray, '/continuum/shape/delta', 10)
    self.pub_tangent = self.create_publisher(Vector3, '/continuum/shape/tangent', 10)
    self.pub_mid_tangent = self.create_publisher(Vector3, '/continuum/shape/mid_tangent', 10)
    self.pub_ready = self.create_publisher(Bool, '/continuum/shape/calibrated', 10)

    self.create_subscription(Quaternion, rotation_topic, self._rotation_callback, 10)
    self.create_subscription(Accel, accel_topic, self._accel_callback, 10)
    if self.use_dual_imu:
      self.create_subscription(Accel, mid_accel_topic, self._mid_accel_callback, 10)
    self.create_service(Trigger, '/capture_shape_zero', self._capture_shape_zero)
    self.create_service(Trigger, '/recalibrate_shape', self._recalibrate_shape)

    publish_rate = float(self.get_parameter('publish_rate_hz').value)
    self.create_timer(1.0 / publish_rate, self._publish_shape)

    servo_zero_file = Path(str(self.get_parameter('servo_zero_file').value))
    if servo_zero_file.exists():
      zero = ServoZero.from_json_file(servo_zero_file)
      self.get_logger().info(
          f'Loaded actuator zero: u=({zero.u1:.0f}, {zero.u2:.0f}, {zero.u3:.0f}) us'
      )
    else:
      self.get_logger().warn(f'Servo zero file not found: {servo_zero_file}')

    mode = 'dual IMU (tip fusion + IMU2 accel)' if self.use_dual_imu else 'tip IMU only'
    self.get_logger().info(
        f'Shape estimator [{mode}] on {rotation_topic}. '
        f'Hold straight {self.calibration_duration:.1f}s or call /capture_shape_zero.'
    )

  def _load_shape_zero(self) -> None:
    if not self.shape_zero_file.exists():
      return
    try:
      import json

      data = json.loads(self.shape_zero_file.read_text())
      self.shape_zero = ShapeState(
          tilt_x_rad=float(data['tilt_x_rad']),
          tilt_y_rad=float(data['tilt_y_rad']),
          kappa=float(data['kappa']),
          phi_rad=float(data['phi_rad']),
          bend_angle_rad=float(data.get('bend_angle_rad', 0.0)),
          tangent_x=float(data.get('tangent_x', 0.0)),
          tangent_y=float(data.get('tangent_y', 0.0)),
          tangent_z=float(data.get('tangent_z', 1.0)),
      )
      self.get_logger().info('Loaded saved shape zero reference.')
    except (OSError, KeyError, TypeError, ValueError) as exc:
      self.get_logger().warn(f'Could not load shape zero: {exc}')

  def _save_shape_zero(self, shape: ShapeState) -> None:
    import json

    payload = {
        'tilt_x_rad': shape.tilt_x_rad,
        'tilt_y_rad': shape.tilt_y_rad,
        'kappa': shape.kappa,
        'phi_rad': shape.phi_rad,
        'bend_angle_rad': shape.bend_angle_rad,
        'tangent_x': shape.tangent_x,
        'tangent_y': shape.tangent_y,
        'tangent_z': shape.tangent_z,
    }
    self.shape_zero_file.parent.mkdir(parents=True, exist_ok=True)
    self.shape_zero_file.write_text(json.dumps(payload, indent=2) + '\n')

  def _reset_calibration(self) -> None:
    self.calibrated = False
    self.calibration_started = None
    self.calibration_quats = []
    self.calibration_mid_accel = []
    self.calibration_mid_gyro = []
    self.q_reference = (1.0, 0.0, 0.0, 0.0)

  def _maybe_finish_calibration(self, stamp: float) -> None:
    if self.calibrated or not self.fusion_received:
      return
    if self.use_dual_imu and not self.mid_received:
      return
    if self.calibration_started is None:
      self.calibration_started = stamp
    if stamp - self.calibration_started < self.calibration_duration:
      return
    if len(self.calibration_quats) < 5:
      return
    if self.use_dual_imu and len(self.calibration_mid_accel) < 5:
      return

    self.q_reference = quat_average(self.calibration_quats)
    if self.use_dual_imu:
      self.mid_estimator.set_calibration(self.calibration_mid_accel, self.calibration_mid_gyro)
    self.calibrated = True
    if self.use_dual_imu:
      self.get_logger().info('Shape calibration complete (dual IMU).')
    else:
      self.get_logger().info('Shape calibration complete (tip IMU).')

  def _rotation_callback(self, msg: Quaternion) -> None:
    stamp = self.get_clock().now().nanoseconds * 1e-9
    self.q_meas = quat_normalize((msg.w, msg.x, msg.y, msg.z))
    self.fusion_received = True

    if not self.calibrated:
      self.calibration_quats.append(self.q_meas)
      self._maybe_finish_calibration(stamp)

  def _accel_callback(self, msg: Accel) -> None:
    self.gyro_mdps = (msg.angular.x, msg.angular.y, msg.angular.z)

  def _mid_accel_callback(self, msg: Accel) -> None:
    stamp = self.get_clock().now().nanoseconds * 1e-9
    self.mid_accel_mg = (msg.linear.x, msg.linear.y, msg.linear.z)
    self.mid_received = True

    if not self.calibrated:
      self.calibration_mid_accel.append(self.mid_accel_mg)
      self.calibration_mid_gyro.append((msg.angular.x, msg.angular.y, msg.angular.z))
      self._maybe_finish_calibration(stamp)

  def _tip_tangent(self) -> Vec3:
    return tangent_from_calibrated_quat(self.q_meas, self.q_reference)

  def _mid_tangent(self) -> Vec3:
    return self.mid_estimator.tangent(self.mid_accel_mg)

  def _current_shape(self) -> Optional[ShapeState]:
    if not self.calibrated:
      return None
    return shape_from_calibrated_quat(self.q_meas, self.q_reference, self.robot_length_m)

  def _dual_segment_kappas(self, tip_tangent: Vec3, mid_tangent: Vec3) -> Tuple[float, float]:
    mid_length = self.robot_length_m * self.mid_imu_arc_fraction
    tip_length = self.robot_length_m - mid_length
    kappa1 = segment_kappa(WORLD_UP, mid_tangent, mid_length)
    kappa2 = segment_kappa(mid_tangent, tip_tangent, tip_length)
    return kappa1, kappa2

  def _publish_shape(self) -> None:
    ready = Bool(data=self.calibrated)
    self.pub_ready.publish(ready)

    shape = self._current_shape()
    if shape is None:
      return

    tip_tangent = self._tip_tangent()
    state = Float64MultiArray()
    state.data = [
        shape.tilt_x_rad,
        shape.tilt_y_rad,
        shape.kappa,
        shape.phi_rad,
        shape.bend_angle_rad,
        self.gyro_mdps[0],
        self.gyro_mdps[1],
        self.gyro_mdps[2],
    ]
    if self.use_dual_imu and self.mid_received:
      mid_tangent = self._mid_tangent()
      kappa1, kappa2 = self._dual_segment_kappas(tip_tangent, mid_tangent)
      state.data.extend([
          mid_tangent[0],
          mid_tangent[1],
          mid_tangent[2],
          kappa1,
          kappa2,
      ])
    self.pub_shape.publish(state)

    delta = Float64MultiArray()
    dtilt_x, dtilt_y, dkappa, dphi = shape.as_delta(self.shape_zero)
    delta.data = [dtilt_x, dtilt_y, dkappa, dphi]
    self.pub_delta.publish(delta)

    tangent = Vector3()
    tangent.x, tangent.y, tangent.z = tip_tangent
    self.pub_tangent.publish(tangent)

    if self.use_dual_imu and self.mid_received:
      mid_tangent = self._mid_tangent()
      mid_msg = Vector3()
      mid_msg.x, mid_msg.y, mid_msg.z = mid_tangent
      self.pub_mid_tangent.publish(mid_msg)

  def _capture_shape_zero(self, request, response):
    del request
    shape = self._current_shape()
    if shape is None:
      response.success = False
      response.message = 'Shape not calibrated yet — hold straight or wait for IMU calibration.'
      return response

    self.shape_zero = shape
    self._save_shape_zero(shape)
    response.success = True
    response.message = (
        f'Saved shape zero: tilt_x={shape.tilt_x_rad:.4f}, '
        f'tilt_y={shape.tilt_y_rad:.4f}, kappa={shape.kappa:.4f}'
    )
    self.get_logger().info(response.message)
    return response

  def _recalibrate_shape(self, request, response):
    del request
    self._reset_calibration()
    response.success = True
    response.message = (
        f'IMU recalibration started — hold straight for {self.calibration_duration:.1f}s'
    )
    return response


def main() -> None:
  rclpy.init()
  node = ShapeEstimator()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
