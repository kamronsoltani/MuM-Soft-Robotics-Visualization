#!/usr/bin/env python3
"""Forward/inverse servo kinematics using fitted Jacobian."""

from __future__ import annotations

from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from continuum_twin.continuum_math import ServoZero, load_json
from continuum_twin.fit_servo_jacobian import default_jacobian_path


class ServoKinematics(Node):
  def __init__(self) -> None:
    super().__init__('servo_kinematics')

    self.declare_parameter(
        'jacobian_file',
        str(default_jacobian_path()),
    )
    self.declare_parameter(
        'servo_zero_file',
        str(Path.home() / '.continuum_servo_zero.json'),
    )
    self.declare_parameter('publish_rate_hz', 20.0)

    self.jacobian_file = Path(str(self.get_parameter('jacobian_file').value))
    self.servo_zero = ServoZero(1500.0, 1500.0, 1500.0)
    self.jacobian: Optional[np.ndarray] = None
    self.jacobian_pinv: Optional[np.ndarray] = None
    self.output_names: List[str] = []
    self._load_servo_zero()
    self._load_jacobian()

    self.servo_us = (1500.0, 1500.0, 1500.0)
    self.measured_delta = np.zeros(4)

    self.pub_predicted = self.create_publisher(Float64MultiArray, '/continuum/kinematics/predicted_delta', 10)
    self.pub_residual = self.create_publisher(Float64MultiArray, '/continuum/kinematics/residual', 10)

    self.create_subscription(Vector3, '/teensy_hub/servo_state_us', self._servo_callback, 10)
    self.create_subscription(Float64MultiArray, '/continuum/shape/delta', self._delta_callback, 10)
    self.create_service(Trigger, '/reload_servo_jacobian', self._reload_jacobian)

    publish_rate = float(self.get_parameter('publish_rate_hz').value)
    self.create_timer(1.0 / publish_rate, self._publish_diagnostics)

  def _load_servo_zero(self) -> None:
    path = Path(str(self.get_parameter('servo_zero_file').value))
    if not path.exists():
      self.get_logger().warn(f'Servo zero file missing: {path}')
      return
    self.servo_zero = ServoZero.from_json_file(path)

  def _load_jacobian(self) -> None:
    if not self.jacobian_file.exists():
      self.get_logger().warn(
          f'Jacobian file not found: {self.jacobian_file}. '
          'Run fit_servo_jacobian on a calibration CSV first.'
      )
      return

    data = load_json(self.jacobian_file)
    self.jacobian = np.array(data['jacobian'], dtype=float)
    self.jacobian_pinv = np.array(data.get('jacobian_pseudoinverse', []), dtype=float)
    if self.jacobian_pinv.size == 0:
      self.jacobian_pinv = np.linalg.pinv(self.jacobian)
    self.output_names = list(data.get('outputs', []))
    metrics = data.get('metrics', {})
    self.get_logger().info(
        f'Loaded Jacobian from {self.jacobian_file} '
        f'({metrics.get("num_samples", "?")} fit samples, rmse={metrics.get("rmse_total", "?")})'
    )

  def _servo_callback(self, msg: Vector3) -> None:
    self.servo_us = (msg.x, msg.y, msg.z)

  def _delta_callback(self, msg: Float64MultiArray) -> None:
    if len(msg.data) >= 4:
      self.measured_delta = np.array(msg.data[:4], dtype=float)

  def _delta_u(self) -> np.ndarray:
    return np.array([
        self.servo_us[0] - self.servo_zero.u1,
        self.servo_us[1] - self.servo_zero.u2,
        self.servo_us[2] - self.servo_zero.u3,
    ])

  def predict_delta_q(self, delta_u: np.ndarray) -> np.ndarray:
    if self.jacobian is None:
      return np.zeros(4)
    return self.jacobian @ delta_u

  def delta_u_from_delta_q(self, delta_q: np.ndarray) -> np.ndarray:
    if self.jacobian_pinv is None:
      return np.zeros(3)
    return self.jacobian_pinv @ delta_q

  def _publish_diagnostics(self) -> None:
    if self.jacobian is None:
      return

    delta_u = self._delta_u()
    predicted = self.predict_delta_q(delta_u)
    residual = self.measured_delta - predicted

    pred_msg = Float64MultiArray()
    pred_msg.data = predicted.tolist()
    self.pub_predicted.publish(pred_msg)

    res_msg = Float64MultiArray()
    res_msg.data = residual.tolist()
    self.pub_residual.publish(res_msg)

  def _reload_jacobian(self, request, response):
    del request
    self._load_servo_zero()
    self._load_jacobian()
    if self.jacobian is None:
      response.success = False
      response.message = f'Failed to load {self.jacobian_file}'
      return response
    response.success = True
    response.message = f'Reloaded Jacobian from {self.jacobian_file}'
    return response


def main() -> None:
  rclpy.init()
  node = ServoKinematics()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
