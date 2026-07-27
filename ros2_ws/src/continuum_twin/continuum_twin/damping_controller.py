#!/usr/bin/env python3
"""IMU-based damping: hold keyboard zero pose and reduce oscillations."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import SetBool, Trigger

from continuum_twin.continuum_math import ServoZero, load_json
from continuum_twin.fit_servo_jacobian import default_jacobian_path


class DampingController(Node):
  def __init__(self) -> None:
    super().__init__('damping_controller')

    self.declare_parameter('jacobian_file', str(default_jacobian_path()))
    self.declare_parameter(
        'servo_zero_file',
        str(Path.home() / '.continuum_servo_zero.json'),
    )
    self.declare_parameter('servo_cmd_topic', '/teensy_hub/servo_cmd_us')
    self.declare_parameter('servo_state_topic', '/teensy_hub/servo_state_us')
    self.declare_parameter('control_rate_hz', 30.0)
    self.declare_parameter('enabled', False)
    self.declare_parameter('servo_min_us', 900.0)
    self.declare_parameter('servo_max_us', 2100.0)
    # Gains are in shape-space (rad, rad/s) BEFORE J_pinv maps to microseconds.
    self.declare_parameter('control_mode', 'tilt_pd')
    self.declare_parameter('kp_tilt', 6.0)
    self.declare_parameter('kp_kappa', 0.0)
    self.declare_parameter('kp_phi', 0.0)
    self.declare_parameter('kd_tilt', 2.5)
    self.declare_parameter('kd_kappa', 0.0)
    self.declare_parameter('kd_phi', 0.0)
    self.declare_parameter('max_correction_du_us', 30.0)
    self.declare_parameter('max_du_step_us', 4.0)
    self.declare_parameter('delta_deadband_tilt', 0.004)
    self.declare_parameter('rate_deadband_tilt', 0.06)
    self.declare_parameter('delta_filter_alpha', 0.08)
    self.declare_parameter('rate_filter_beta', 0.08)
    self.declare_parameter('cmd_smooth_alpha', 0.12)
    self.declare_parameter('use_gyro_assist', False)
    self.declare_parameter('gyro_assist_weight', 0.25)
    self.declare_parameter('reload_zero_period_sec', 0.0)
    self.declare_parameter('gain_ramp_sec', 2.0)
    self.declare_parameter('enable_max_tilt_rad', 0.08)

    self.jacobian_file = Path(str(self.get_parameter('jacobian_file').value))
    self.servo_zero_file = Path(str(self.get_parameter('servo_zero_file').value))
    self.enabled = bool(self.get_parameter('enabled').value)
    self.control_mode = str(self.get_parameter('control_mode').value)
    self.servo_zero = ServoZero(1500.0, 1500.0, 1500.0)
    self.jacobian_pinv: Optional[np.ndarray] = None
    self._load_servo_zero()
    self._load_jacobian()

    self.servo_min_us = float(self.get_parameter('servo_min_us').value)
    self.servo_max_us = float(self.get_parameter('servo_max_us').value)
    self.max_correction_du_us = float(self.get_parameter('max_correction_du_us').value)
    self.max_du_step_us = float(self.get_parameter('max_du_step_us').value)
    self.kp = self._read_gain_vector('kp')
    self.kd = self._read_gain_vector('kd')
    if self.control_mode == 'tilt_damp':
      self.kp[:] = 0.0
    self.delta_deadband_tilt = float(self.get_parameter('delta_deadband_tilt').value)
    self.rate_deadband_tilt = float(self.get_parameter('rate_deadband_tilt').value)
    self.delta_filter_alpha = float(self.get_parameter('delta_filter_alpha').value)
    self.rate_filter_beta = float(self.get_parameter('rate_filter_beta').value)
    self.cmd_smooth_alpha = float(self.get_parameter('cmd_smooth_alpha').value)
    self.use_gyro_assist = bool(self.get_parameter('use_gyro_assist').value)
    self.gyro_assist_weight = float(self.get_parameter('gyro_assist_weight').value)
    self.reload_zero_period_sec = float(self.get_parameter('reload_zero_period_sec').value)
    self.gain_ramp_sec = float(self.get_parameter('gain_ramp_sec').value)
    self.enable_max_tilt_rad = float(self.get_parameter('enable_max_tilt_rad').value)

    self.shape_ready = False
    self.delta_q_raw = np.zeros(4)
    self.delta_q = np.zeros(4)
    self.shape_hold_offset = np.zeros(4)
    self.gyro_mdps = np.zeros(3)
    self.q_dot = np.zeros(4)
    self.prev_delta_q = np.zeros(4)
    self.prev_time: Optional[float] = None
    self.enabled_at: Optional[float] = None
    self.gain_scale = 0.0

    self.servo_state = np.array(self.servo_zero.as_tuple())
    self.u_cmd = np.array(self.servo_zero.as_tuple())
    self.u_zero = np.array(self.servo_zero.as_tuple())

    cmd_topic = str(self.get_parameter('servo_cmd_topic').value)
    state_topic = str(self.get_parameter('servo_state_topic').value)

    self.pub_cmd = self.create_publisher(Vector3, cmd_topic, 10)
    self.pub_enabled = self.create_publisher(Bool, '/continuum/damping/enabled', 10)
    self.pub_correction = self.create_publisher(Float64MultiArray, '/continuum/damping/correction_du', 10)
    self.pub_debug = self.create_publisher(Float64MultiArray, '/continuum/damping/debug', 10)

    self.create_subscription(Bool, '/continuum/shape/calibrated', self._ready_callback, 10)
    self.create_subscription(Float64MultiArray, '/continuum/shape/delta', self._delta_callback, 10)
    self.create_subscription(Float64MultiArray, '/continuum/shape/state', self._state_callback, 10)
    self.create_subscription(Vector3, state_topic, self._servo_state_callback, 10)
    self.create_subscription(Bool, '/continuum/calibration/zeros_updated', self._zeros_updated_callback, 10)
    self.create_subscription(Vector3, '/continuum/damping/hold_us', self._hold_us_callback, 10)
    self.create_subscription(
        Float64MultiArray, '/continuum/damping/shape_hold_delta', self._shape_hold_delta_callback, 10,
    )

    self.create_service(SetBool, '/enable_damping', self._enable_service)
    self.create_service(Trigger, '/reload_damping_jacobian', self._reload_service)
    self.create_service(Trigger, '/reload_servo_zero', self._reload_zero_service)

    control_rate = float(self.get_parameter('control_rate_hz').value)
    self.create_timer(1.0 / control_rate, self._control_timer)
    if self.reload_zero_period_sec > 0.0:
      self.create_timer(self.reload_zero_period_sec, self._reload_servo_zero_quiet)

    self.add_on_set_parameters_callback(self._on_set_parameters)

    self.get_logger().info(
        f'Damping ready mode={self.control_mode} kp_tilt={self.kp[0]:.2f} kd_tilt={self.kd[0]:.2f} '
        f'max_du={self.max_correction_du_us:.0f}us. Enable with keyboard t or /enable_damping.'
    )

  def _read_gain_vector(self, prefix: str) -> np.ndarray:
    return np.array([
        float(self.get_parameter(f'{prefix}_tilt').value),
        float(self.get_parameter(f'{prefix}_tilt').value),
        float(self.get_parameter(f'{prefix}_kappa').value),
        float(self.get_parameter(f'{prefix}_phi').value),
    ])

  def _apply_control_mode(self) -> None:
    if self.control_mode == 'tilt_damp':
      self.kp[:] = 0.0
    else:
      self.kp = self._read_gain_vector('kp')
    self.kd = self._read_gain_vector('kd')

  def _on_set_parameters(self, params) -> SetParametersResult:
    for param in params:
      name = param.name
      if name == 'control_mode':
        self.control_mode = str(param.value)
        self._apply_control_mode()
      elif name == 'kp_tilt':
        value = float(param.value)
        self.kp[0] = value
        self.kp[1] = value
      elif name == 'kd_tilt':
        value = float(param.value)
        self.kd[0] = value
        self.kd[1] = value
      elif name == 'max_correction_du_us':
        self.max_correction_du_us = float(param.value)
      elif name == 'max_du_step_us':
        self.max_du_step_us = float(param.value)
      elif name == 'delta_deadband_tilt':
        self.delta_deadband_tilt = float(param.value)
      elif name == 'rate_deadband_tilt':
        self.rate_deadband_tilt = float(param.value)
      elif name == 'gain_ramp_sec':
        self.gain_ramp_sec = float(param.value)
      elif name == 'cmd_smooth_alpha':
        self.cmd_smooth_alpha = float(param.value)
    return SetParametersResult(successful=True)

  def _u_zero_array(self) -> np.ndarray:
    return np.array(self.servo_zero.as_tuple())

  def _load_servo_zero(self) -> None:
    if not self.servo_zero_file.exists():
      self.get_logger().warn(f'Servo zero file missing: {self.servo_zero_file}')
      return
    self.servo_zero = ServoZero.from_json_file(self.servo_zero_file)
    self.u_zero = self._u_zero_array()
    if not getattr(self, 'enabled', False):
      self.u_cmd = self.u_zero.copy()
    self.get_logger().info(
        f'Actuator zero: ({self.servo_zero.u1:.0f}, {self.servo_zero.u2:.0f}, {self.servo_zero.u3:.0f}) us'
    )

  def _load_jacobian(self) -> None:
    if not self.jacobian_file.exists():
      self.get_logger().error(f'Jacobian file not found: {self.jacobian_file}')
      self.jacobian_pinv = None
      return

    data = load_json(self.jacobian_file)
    jacobian = np.array(data['jacobian'], dtype=float)
    pinv = np.array(data.get('jacobian_pseudoinverse', []), dtype=float)
    self.jacobian_pinv = pinv if pinv.size else np.linalg.pinv(jacobian)

  def _reload_servo_zero_quiet(self) -> None:
    # Only reload from disk when damping is off; periodic reload was fighting hold_us jog.
    if self.enabled:
      return
    self._load_servo_zero()

  def _zeros_updated_callback(self, msg: Bool) -> None:
    if not msg.data:
      return
    self._load_servo_zero()
    self.u_cmd = self.u_zero.copy()
    self.shape_hold_offset = np.zeros(4)
    self.prev_time = None
    self.q_dot = np.zeros(4)
    self.get_logger().info('Reloaded keyboard servo zero for damping.')

  def _ready_callback(self, msg: Bool) -> None:
    self.shape_ready = bool(msg.data)

  def _delta_callback(self, msg: Float64MultiArray) -> None:
    if len(msg.data) < 4:
      return
    self.delta_q_raw = np.array(msg.data[:4], dtype=float)
    alpha = self.delta_filter_alpha
    self.delta_q = alpha * self.delta_q_raw + (1.0 - alpha) * self.delta_q

  def _state_callback(self, msg: Float64MultiArray) -> None:
    if len(msg.data) >= 8:
      self.gyro_mdps = np.array(msg.data[5:8], dtype=float)

  def _servo_state_callback(self, msg: Vector3) -> None:
    self.servo_state = np.array([msg.x, msg.y, msg.z], dtype=float)

  def _hold_us_callback(self, msg: Vector3) -> None:
    """Move the damped hold pose without disabling damping."""
    u = self._clamp_us(np.array([msg.x, msg.y, msg.z], dtype=float))
    self.u_zero = u.copy()
    self.u_cmd = u.copy()
    self.servo_zero = ServoZero(float(u[0]), float(u[1]), float(u[2]))
    self.shape_hold_offset = self.delta_q.copy()
    self.prev_time = None
    self.q_dot = np.zeros(4)

  def _shape_hold_delta_callback(self, msg: Float64MultiArray) -> None:
    if len(msg.data) < 4:
      return
    self.shape_hold_offset = np.array(msg.data[:4], dtype=float)
    self.prev_time = None
    self.q_dot = np.zeros(4)

  def _apply_deadband(self, err: np.ndarray, rate: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    err_out = err.copy()
    rate_out = rate.copy()
    for index in range(2):
      if abs(err_out[index]) < self.delta_deadband_tilt:
        err_out[index] = 0.0
      if abs(rate_out[index]) < self.rate_deadband_tilt:
        rate_out[index] = 0.0
    if self.control_mode in ('tilt_pd', 'tilt_damp'):
      err_out[2:] = 0.0
      rate_out[2:] = 0.0
    return err_out, rate_out

  def _update_q_dot(self, now: float) -> None:
    if self.prev_time is None:
      self.prev_time = now
      self.prev_delta_q = self.delta_q.copy()
      return

    dt = max(now - self.prev_time, 1e-3)
    raw_rate = (self.delta_q - self.prev_delta_q) / dt

    if self.use_gyro_assist:
      gyro_rad_s = self.gyro_mdps * (math.pi / 180.0 / 1000.0)
      raw_rate[:2] = (
          self.gyro_assist_weight * gyro_rad_s[:2]
          + (1.0 - self.gyro_assist_weight) * raw_rate[:2]
      )

    beta = self.rate_filter_beta
    self.q_dot = beta * raw_rate + (1.0 - beta) * self.q_dot
    self.prev_delta_q = self.delta_q.copy()
    self.prev_time = now

  def _clamp_du(self, delta_u: np.ndarray) -> np.ndarray:
    limited = delta_u.copy()
    for index in range(3):
      limited[index] = float(np.clip(
          limited[index],
          -self.max_correction_du_us,
          self.max_correction_du_us,
      ))
    norm = float(np.linalg.norm(limited))
    max_norm = self.max_correction_du_us * math.sqrt(3.0)
    if norm > max_norm and norm > 1e-9:
      limited *= max_norm / norm
    return limited

  def _clamp_us(self, values: np.ndarray) -> np.ndarray:
    return np.clip(values, self.servo_min_us, self.servo_max_us)

  def _rate_limit(self, target: np.ndarray, current: np.ndarray) -> np.ndarray:
    delta = target - current
    delta = np.clip(delta, -self.max_du_step_us, self.max_du_step_us)
    return current + delta

  def _current_gain_scale(self, now: float) -> float:
    if not self.enabled or self.enabled_at is None or self.gain_ramp_sec <= 0.0:
      return 1.0 if self.enabled else 0.0
    elapsed = max(0.0, now - self.enabled_at)
    return min(1.0, elapsed / self.gain_ramp_sec)

  def _control_timer(self) -> None:
    self.pub_enabled.publish(Bool(data=self.enabled))

    if not self.enabled or self.jacobian_pinv is None or not self.shape_ready:
      return

    now = self.get_clock().now().nanoseconds * 1e-9
    self.gain_scale = self._current_gain_scale(now)
    self._update_q_dot(now)

    u_base = self.u_zero.copy()
    err, rate = self._apply_deadband(self.delta_q - self.shape_hold_offset, self.q_dot)

    if np.linalg.norm(err[:2]) < 1e-9 and np.linalg.norm(rate[:2]) < 1e-9:
      target_u = u_base
      delta_u = np.zeros(3)
    else:
      shape_correction = self.gain_scale * (-self.kp * err - self.kd * rate)
      delta_u = self._clamp_du(self.jacobian_pinv @ shape_correction)
      target_u = self._clamp_us(u_base + delta_u)

    self.u_cmd = self._rate_limit(target_u, self.u_cmd)
    alpha = self.cmd_smooth_alpha
    self.u_cmd = self._clamp_us(alpha * self.u_cmd + (1.0 - alpha) * target_u)

    cmd = Vector3()
    cmd.x, cmd.y, cmd.z = self.u_cmd.tolist()
    self.pub_cmd.publish(cmd)

    self.pub_correction.publish(Float64MultiArray(data=delta_u.tolist()))
    debug = Float64MultiArray()
    debug.data = [
        float(err[0]), float(err[1]), float(rate[0]), float(rate[1]),
        float(delta_u[0]), float(delta_u[1]), float(delta_u[2]),
        float(self.gain_scale),
    ]
    self.pub_debug.publish(debug)

  def _enable_service(self, request, response):
    want_enable = bool(request.data)
    if want_enable:
      if not self.shape_ready:
        response.success = False
        response.message = (
            'Refuse enable: shape not calibrated yet. '
            'Wait ~3 s with robot straight or click Redo IMU Cal.'
        )
        self.get_logger().warn(response.message)
        return response

      if self.jacobian_pinv is None:
        response.success = False
        response.message = (
            f'Refuse enable: Jacobian missing at {self.jacobian_file}. '
            'Run calibration fit first.'
        )
        self.get_logger().warn(response.message)
        return response

      tilt_err = float(np.linalg.norm(self.delta_q[:2]))
      if tilt_err > self.enable_max_tilt_rad:
        self.get_logger().warn(
            f'Enabling at current pose with tilt offset {tilt_err:.3f} rad '
            f'(limit {self.enable_max_tilt_rad:.3f}).'
        )

      self._load_servo_zero()
      self.u_zero = self._clamp_us(self.servo_state.copy())
      self.u_cmd = self.u_zero.copy()
      self.servo_zero = ServoZero(float(self.u_zero[0]), float(self.u_zero[1]), float(self.u_zero[2]))
      self.shape_hold_offset = self.delta_q.copy()
      self.enabled = True
      self.enabled_at = self.get_clock().now().nanoseconds * 1e-9
      self.prev_time = None
      self.q_dot = np.zeros(4)
      self.gain_scale = 0.0
      self.get_logger().info(
          f'Damping ENABLED (ramping {self.gain_ramp_sec:.1f}s) — hold '
          f'({self.u_zero[0]:.0f}, {self.u_zero[1]:.0f}, {self.u_zero[2]:.0f}) us'
      )
    else:
      self.enabled = False
      self.enabled_at = None
      self.gain_scale = 0.0
      self.get_logger().info('Damping DISABLED — keyboard teleop can take over.')

    response.success = True
    response.message = f'damping enabled={self.enabled}'
    return response

  def _reload_service(self, request, response):
    del request
    self._load_servo_zero()
    self._load_jacobian()
    if self.jacobian_pinv is None:
      response.success = False
      response.message = f'Failed to load Jacobian from {self.jacobian_file}'
      return response
    response.success = True
    response.message = 'Reloaded damping Jacobian and servo zero.'
    return response

  def _reload_zero_service(self, request, response):
    del request
    self._load_servo_zero()
    if self.enabled:
      self.u_cmd = self.u_zero.copy()
    response.success = True
    response.message = 'Reloaded keyboard servo zero.'
    return response


def main() -> None:
  rclpy.init()
  node = DampingController()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
