#!/usr/bin/env python3
"""Log synchronized servo and shape data for Jacobian calibration."""

from __future__ import annotations

import csv
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Deque, List, Optional

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

from continuum_twin.continuum_math import ServoZero, save_json


CSV_HEADER = [
    'timestamp_ns',
    'u1_us', 'u2_us', 'u3_us',
    'du1_us', 'du2_us', 'du3_us',
    'tilt_x_rad', 'tilt_y_rad', 'kappa', 'phi_rad', 'bend_angle_rad',
    'dtilt_x_rad', 'dtilt_y_rad', 'dkappa', 'dphi_rad',
    'gyro_x_mdps', 'gyro_y_mdps', 'gyro_z_mdps',
    'sample_tag',
]


@dataclass
class Sample:
  timestamp_ns: int
  u1: float
  u2: float
  u3: float
  du1: float
  du2: float
  du3: float
  shape: List[float]
  delta: List[float]
  sample_tag: str = ''


class CalibrationLogger(Node):
  def __init__(self) -> None:
    super().__init__('calibration_logger')

    self.declare_parameter('log_rate_hz', 20.0)
    self.declare_parameter(
        'output_dir',
        str(Path.home() / 'continuum_calibration'),
    )
    self.declare_parameter(
        'servo_zero_file',
        str(Path.home() / '.continuum_servo_zero.json'),
    )
    self.declare_parameter('auto_start', False)

    self.output_dir = Path(str(self.get_parameter('output_dir').value))
    self.servo_zero_file = Path(str(self.get_parameter('servo_zero_file').value))
    self.servo_zero = ServoZero(1500.0, 1500.0, 1500.0)
    self._load_servo_zero()

    self.logging_enabled = bool(self.get_parameter('auto_start').value)
    self.session_path: Optional[Path] = None
    self.csv_file = None
    self.csv_writer = None
    self.sample_count = 0

    self.servo_us = (1500.0, 1500.0, 1500.0)
    self.shape_state: List[float] = []
    self.shape_delta: List[float] = []
    self.shape_ready = False
    self.recent_samples: Deque[Sample] = deque(maxlen=100)

    self.create_subscription(Vector3, '/teensy_hub/servo_state_us', self._servo_callback, 10)
    self.create_subscription(Float64MultiArray, '/continuum/shape/state', self._shape_callback, 10)
    self.create_subscription(Float64MultiArray, '/continuum/shape/delta', self._delta_callback, 10)
    self.create_subscription(Bool, '/continuum/shape/calibrated', self._ready_callback, 10)

    self.create_service(Trigger, 'start_calibration_log', self._start_log)
    self.create_service(Trigger, 'stop_calibration_log', self._stop_log)
    self.create_service(Trigger, 'mark_zero_sample', self._mark_zero)
    self.create_service(Trigger, 'save_session_metadata', self._save_metadata)

    log_rate = float(self.get_parameter('log_rate_hz').value)
    self.create_timer(1.0 / log_rate, self._log_timer)

    self.get_logger().info(f'Calibration logger ready. Output dir: {self.output_dir}')
    self.get_logger().info('Services: /start_calibration_log, /stop_calibration_log, /mark_zero_sample')

    if self.logging_enabled:
      self._open_session()

  def _load_servo_zero(self) -> None:
    if not self.servo_zero_file.exists():
      self.get_logger().warn(
          f'Servo zero file missing ({self.servo_zero_file}); using 1500 us until you press z in teleop.'
      )
      return
    try:
      self.servo_zero = ServoZero.from_json_file(self.servo_zero_file)
      self.get_logger().info(
          f'Actuator zero: ({self.servo_zero.u1:.0f}, {self.servo_zero.u2:.0f}, {self.servo_zero.u3:.0f}) us'
      )
    except (OSError, KeyError, TypeError, ValueError) as exc:
      self.get_logger().warn(f'Could not load servo zero: {exc}')

  def _servo_callback(self, msg: Vector3) -> None:
    self.servo_us = (msg.x, msg.y, msg.z)

  def _shape_callback(self, msg: Float64MultiArray) -> None:
    self.shape_state = list(msg.data)

  def _delta_callback(self, msg: Float64MultiArray) -> None:
    self.shape_delta = list(msg.data)

  def _ready_callback(self, msg: Bool) -> None:
    self.shape_ready = bool(msg.data)

  def _open_session(self) -> None:
    self.output_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    self.session_path = self.output_dir / f'calibration_{stamp}.csv'
    self.csv_file = self.session_path.open('w', newline='')
    self.csv_writer = csv.writer(self.csv_file)
    self.csv_writer.writerow(CSV_HEADER)
    self.sample_count = 0
    self.logging_enabled = True
    self.get_logger().info(f'Logging to {self.session_path}')

  def _close_session(self) -> None:
    if self.csv_file is not None:
      self.csv_file.close()
      self.csv_file = None
      self.csv_writer = None

  def _current_sample(self, tag: str = '') -> Optional[Sample]:
    if len(self.shape_state) < 8 or len(self.shape_delta) < 4:
      return None

    du = (
        self.servo_us[0] - self.servo_zero.u1,
        self.servo_us[1] - self.servo_zero.u2,
        self.servo_us[2] - self.servo_zero.u3,
    )
    return Sample(
        timestamp_ns=self.get_clock().now().nanoseconds,
        u1=self.servo_us[0],
        u2=self.servo_us[1],
        u3=self.servo_us[2],
        du1=du[0],
        du2=du[1],
        du3=du[2],
        shape=self.shape_state,
        delta=self.shape_delta,
        sample_tag=tag,
    )

  def _write_sample(self, sample: Sample) -> None:
    if self.csv_writer is None:
      return

    self.csv_writer.writerow([
        sample.timestamp_ns,
        f'{sample.u1:.2f}', f'{sample.u2:.2f}', f'{sample.u3:.2f}',
        f'{sample.du1:.2f}', f'{sample.du2:.2f}', f'{sample.du3:.2f}',
        f'{sample.shape[0]:.8f}', f'{sample.shape[1]:.8f}', f'{sample.shape[2]:.8f}',
        f'{sample.shape[3]:.8f}', f'{sample.shape[4]:.8f}',
        f'{sample.delta[0]:.8f}', f'{sample.delta[1]:.8f}',
        f'{sample.delta[2]:.8f}', f'{sample.delta[3]:.8f}',
        f'{sample.shape[5]:.2f}', f'{sample.shape[6]:.2f}', f'{sample.shape[7]:.2f}',
        sample.sample_tag,
    ])
    self.sample_count += 1

  def _log_timer(self) -> None:
    if not self.logging_enabled:
      return
    if not self.shape_ready:
      return

    sample = self._current_sample()
    if sample is None:
      return

    self.recent_samples.append(sample)
    self._write_sample(sample)

  def _start_log(self, request, response):
    del request
    if self.logging_enabled:
      response.success = True
      response.message = f'Already logging to {self.session_path}'
      return response

    self._open_session()
    response.success = True
    response.message = f'Started logging to {self.session_path}'
    return response

  def _stop_log(self, request, response):
    del request
    if not self.logging_enabled:
      response.success = False
      response.message = 'Logger is not running.'
      return response

    path = self.session_path
    count = self.sample_count
    self.logging_enabled = False
    self._close_session()
    response.success = True
    response.message = f'Stopped logging ({count} samples) -> {path}'
    self.get_logger().info(response.message)
    return response

  def _mark_zero(self, request, response):
    del request
    if not self.recent_samples:
      response.success = False
      response.message = 'No recent samples yet.'
      return response

    for sample in list(self.recent_samples)[-10:]:
      tagged = replace(sample, sample_tag='zero')
      self.recent_samples.append(tagged)
      if self.logging_enabled:
        self._write_sample(tagged)

    response.success = True
    response.message = 'Marked recent samples with tag=zero'
    return response

  def _save_metadata(self, request, response):
    del request
    if self.session_path is None:
      response.success = False
      response.message = 'No active session.'
      return response

    metadata = {
        'session_csv': str(self.session_path),
        'servo_zero_us': {
            'u1': self.servo_zero.u1,
            'u2': self.servo_zero.u2,
            'u3': self.servo_zero.u3,
        },
        'servo_zero_file': str(self.servo_zero_file),
        'sample_count': self.sample_count,
        'shape_topics': {
            'state': '/continuum/shape/state',
            'delta': '/continuum/shape/delta',
        },
    }
    meta_path = self.session_path.with_suffix('.json')
    save_json(meta_path, metadata)
    response.success = True
    response.message = f'Saved metadata to {meta_path}'
    return response


def main() -> None:
  rclpy.init()
  node = CalibrationLogger()
  try:
    rclpy.spin(node)
  finally:
    node._close_session()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
