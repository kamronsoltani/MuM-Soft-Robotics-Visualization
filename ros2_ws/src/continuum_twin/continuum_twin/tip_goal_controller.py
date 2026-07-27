#!/usr/bin/env python3
"""RViz click-to-go: map a clicked point to servo / damped hold commands."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Vector3
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray

from continuum_twin.continuum_math import (
    WORLD_UP,
    ServoZero,
    ShapeState,
    load_json,
    normalize,
    shape_from_tangent,
)
from continuum_twin.fit_servo_jacobian import default_jacobian_path


class TipGoalController(Node):
  def __init__(self) -> None:
    super().__init__('tip_goal_controller')

    self.declare_parameter('robot_length_m', 0.1905)
    self.declare_parameter('visual_length_scale', 0.5)
    self.declare_parameter('jacobian_file', str(default_jacobian_path()))
    self.declare_parameter(
        'servo_zero_file',
        str(Path.home() / '.continuum_servo_zero.json'),
    )
    self.declare_parameter(
        'shape_zero_file',
        str(Path.home() / '.continuum_shape_zero.json'),
    )
    self.declare_parameter('clicked_point_topic', '/clicked_point')
    self.declare_parameter('max_step_du_us', 25.0)
    self.declare_parameter('max_goal_du_us', 120.0)
    self.declare_parameter('move_rate_hz', 10.0)
    self.declare_parameter('servo_min_us', 900.0)
    self.declare_parameter('servo_max_us', 2100.0)

    self.robot_length_m = float(self.get_parameter('robot_length_m').value)
    self.visual_length_scale = max(float(self.get_parameter('visual_length_scale').value), 1e-3)
    self.max_step_du_us = float(self.get_parameter('max_step_du_us').value)
    self.max_goal_du_us = float(self.get_parameter('max_goal_du_us').value)
    self.servo_min_us = float(self.get_parameter('servo_min_us').value)
    self.servo_max_us = float(self.get_parameter('servo_max_us').value)

    self.servo_zero = ServoZero(1500.0, 1500.0, 1500.0)
    self.shape_zero = ShapeState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    self.jacobian_pinv: Optional[np.ndarray] = None

    self.current_delta = np.zeros(4)
    self.servo_state = np.array(self.servo_zero.as_tuple())
    self.damping_enabled = False
    self.goal_marker_point = (0.0, 0.0, self.robot_length_m * self.visual_length_scale)

    self._move_target: Optional[np.ndarray] = None
    self._move_active = False

    self._load_servo_zero()
    self._load_shape_zero()
    self._load_jacobian()

    clicked_topic = str(self.get_parameter('clicked_point_topic').value)
    self.create_subscription(PointStamped, clicked_topic, self._clicked_point_callback, 10)
    self.create_subscription(Float64MultiArray, '/continuum/shape/delta', self._delta_callback, 10)
    self.create_subscription(Vector3, '/teensy_hub/servo_state_us', self._servo_state_callback, 10)
    self.create_subscription(Bool, '/continuum/damping/enabled', self._damping_callback, 10)
    self.create_subscription(Bool, '/continuum/calibration/zeros_updated', self._zeros_updated_callback, 10)

    self.hold_pub = self.create_publisher(Vector3, '/continuum/damping/hold_us', 10)
    self.shape_hold_pub = self.create_publisher(Float64MultiArray, '/continuum/damping/shape_hold_delta', 10)
    self.servo_pub = self.create_publisher(Vector3, '/teensy_hub/servo_cmd_us', 10)
    self.marker_pub = self.create_publisher(MarkerArray, '/continuum/goal_markers', 10)

    move_rate = float(self.get_parameter('move_rate_hz').value)
    self.create_timer(1.0 / move_rate, self._move_timer)
    self.create_timer(0.5, self._publish_goal_marker)

    self.get_logger().info(
        f'Click-to-go ready on {clicked_topic}. '
        'In RViz select "Publish Point", then click a target direction.'
    )

  def _load_servo_zero(self) -> None:
    path = Path(str(self.get_parameter('servo_zero_file').value))
    if path.exists():
      self.servo_zero = ServoZero.from_json_file(path)
      self.servo_state = np.array(self.servo_zero.as_tuple())

  def _load_shape_zero(self) -> None:
    path = Path(str(self.get_parameter('shape_zero_file').value))
    if not path.exists():
      return
    try:
      data = json.loads(path.read_text())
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
    except (OSError, KeyError, TypeError, ValueError) as exc:
      self.get_logger().warn(f'Could not load shape zero: {exc}')

  def _load_jacobian(self) -> None:
    path = Path(str(self.get_parameter('jacobian_file').value))
    if not path.exists():
      self.get_logger().error(f'Jacobian missing: {path}')
      return
    data = load_json(path)
    pinv = np.array(data.get('jacobian_pseudoinverse', []), dtype=float)
    jacobian = np.array(data['jacobian'], dtype=float)
    self.jacobian_pinv = pinv if pinv.size else np.linalg.pinv(jacobian)

  def _delta_callback(self, msg: Float64MultiArray) -> None:
    if len(msg.data) >= 4:
      self.current_delta = np.array(msg.data[:4], dtype=float)

  def _servo_state_callback(self, msg: Vector3) -> None:
    self.servo_state = np.array([msg.x, msg.y, msg.z], dtype=float)

  def _damping_callback(self, msg: Bool) -> None:
    self.damping_enabled = bool(msg.data)

  def _zeros_updated_callback(self, msg: Bool) -> None:
    if msg.data:
      self._load_servo_zero()
      self._load_shape_zero()

  def _clamp_us(self, values: np.ndarray) -> np.ndarray:
    return np.clip(values, self.servo_min_us, self.servo_max_us)

  def _click_to_target_shape(self, point) -> ShapeState:
    # RViz draws a scaled arc; convert click back to physical coordinates.
    physical = (
        point.x / self.visual_length_scale,
        point.y / self.visual_length_scale,
        point.z / self.visual_length_scale,
    )
    tangent = normalize(physical)
    if tangent[2] < 0.05:
      self.get_logger().warn('Click rejected: target is below the base plane.')
      return shape_from_tangent(WORLD_UP, self.robot_length_m)
    return shape_from_tangent(tangent, self.robot_length_m)

  def _solve_delta_u(self, goal_delta: np.ndarray) -> np.ndarray:
    if self.jacobian_pinv is None:
      return np.zeros(3)
    delta_q = goal_delta - self.current_delta
    delta_u = self.jacobian_pinv @ delta_q
    norm = float(np.linalg.norm(delta_u))
    if norm > self.max_goal_du_us and norm > 1e-9:
      delta_u *= self.max_goal_du_us / norm
    return delta_u

  def _publish_command(self, us: np.ndarray) -> None:
    msg = Vector3()
    msg.x, msg.y, msg.z = us.tolist()
    if self.damping_enabled:
      self.hold_pub.publish(msg)
    else:
      self.servo_pub.publish(msg)

  def _clicked_point_callback(self, msg: PointStamped) -> None:
    if self.jacobian_pinv is None:
      self.get_logger().error('No Jacobian loaded — run calibration fit first.')
      return

    target_shape = self._click_to_target_shape(msg.point)
    goal_delta = np.array(target_shape.as_delta(self.shape_zero), dtype=float)

    shape_msg = Float64MultiArray()
    shape_msg.data = goal_delta.tolist()
    self.shape_hold_pub.publish(shape_msg)

    u_zero = np.array(self.servo_zero.as_tuple())
    delta_u = self._solve_delta_u(goal_delta)
    self._move_target = self._clamp_us(u_zero + delta_u)
    self._move_active = True

    self.goal_marker_point = (msg.point.x, msg.point.y, msg.point.z)
    self.get_logger().info(
        f'Goal: tilt=({goal_delta[0]:+.3f},{goal_delta[1]:+.3f}) '
        f'kappa={goal_delta[2]:+.4f} du=({delta_u[0]:+.1f},{delta_u[1]:+.1f},{delta_u[2]:+.1f})'
    )

  def _move_timer(self) -> None:
    if not self._move_active or self._move_target is None:
      return

    current = self.servo_state.copy()
    delta = self._move_target - current
    step = np.clip(delta, -self.max_step_du_us, self.max_step_du_us)
    next_us = self._clamp_us(current + step)
    self._publish_command(next_us)

    if float(np.linalg.norm(self._move_target - next_us)) < 2.0:
      self._publish_command(self._move_target)
      self._move_active = False
      self.get_logger().info('Click goal move complete.')

  def _publish_goal_marker(self) -> None:
    marker = Marker()
    marker.header.frame_id = 'world'
    marker.header.stamp = self.get_clock().now().to_msg()
    marker.ns = 'continuum_goal'
    marker.id = 0
    marker.type = Marker.SPHERE
    marker.action = Marker.ADD
    marker.pose.position.x = self.goal_marker_point[0]
    marker.pose.position.y = self.goal_marker_point[1]
    marker.pose.position.z = self.goal_marker_point[2]
    marker.pose.orientation.w = 1.0
    marker.scale.x = 0.02
    marker.scale.y = 0.02
    marker.scale.z = 0.02
    marker.color.r = 0.1
    marker.color.g = 0.85
    marker.color.b = 0.2
    marker.color.a = 0.9

    arr = MarkerArray()
    arr.markers = [marker]
    self.marker_pub.publish(arr)


def main() -> None:
  rclpy.init()
  node = TipGoalController()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
