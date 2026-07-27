#!/usr/bin/env python3

from __future__ import annotations

import json
import time
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

NUM_MOTORS = 6
MOTOR_PINS = (1, 2, 3, 4, 5, 6)
LEGACY_INDICES = (1, 3, 5)  # pins 2, 4, 6 for older 3-motor stack
DEFAULT_CENTER_US = 1500.0
MIN_US = 900.0
MAX_US = 2100.0


class ServoGuiNode(Node):
  def __init__(self) -> None:
    super().__init__('servo_gui')
    self.declare_parameter(
        'zero_offset_file',
        str(Path.home() / '.continuum_servo_zero.json'),
    )
    self.declare_parameter('servo_cmd_topic', '/teensy_hub/servo_cmd_6')
    self.declare_parameter('servo_state_topic', '/teensy_hub/servo_state_6')

    self.zero_offset_file = Path(str(self.get_parameter('zero_offset_file').value))
    cmd_topic = str(self.get_parameter('servo_cmd_topic').value)
    state_topic = str(self.get_parameter('servo_state_topic').value)

    self.shape_ready = False
    self.motor_us = [DEFAULT_CENTER_US] * NUM_MOTORS
    self.zero_us = [DEFAULT_CENTER_US] * NUM_MOTORS
    self._load_zero_file()

    self.servo_pub = self.create_publisher(Float64MultiArray, cmd_topic, 10)
    self.zeros_updated_pub = self.create_publisher(Bool, '/continuum/calibration/zeros_updated', 10)

    self.create_subscription(Bool, '/continuum/shape/calibrated', self._shape_cb, 10)
    self.create_subscription(Float64MultiArray, state_topic, self._servo_state_cb, 10)

    self.capture_shape_client = self.create_client(Trigger, '/capture_shape_zero')
    self.recalibrate_shape_client = self.create_client(Trigger, '/recalibrate_shape')
    self.recalibrate_twin_client = self.create_client(Trigger, '/calibrate')

  def _load_zero_file(self) -> None:
    if not self.zero_offset_file.exists():
      return
    try:
      data = json.loads(self.zero_offset_file.read_text())
      if 'motors_us' in data and isinstance(data['motors_us'], list) and len(data['motors_us']) >= NUM_MOTORS:
        self.zero_us = [float(v) for v in data['motors_us'][:NUM_MOTORS]]
        self.motor_us = self.zero_us.copy()
        return
      if all(key in data for key in ('x', 'y', 'z')):
        self.zero_us = [DEFAULT_CENTER_US] * NUM_MOTORS
        self.zero_us[LEGACY_INDICES[0]] = float(data['x'])
        self.zero_us[LEGACY_INDICES[1]] = float(data['y'])
        self.zero_us[LEGACY_INDICES[2]] = float(data['z'])
        self.motor_us = self.zero_us.copy()
    except (OSError, KeyError, TypeError, ValueError):
      pass

  def _shape_cb(self, msg: Bool) -> None:
    self.shape_ready = bool(msg.data)

  def _servo_state_cb(self, msg: Float64MultiArray) -> None:
    if len(msg.data) >= NUM_MOTORS:
      self.motor_us = [float(v) for v in msg.data[:NUM_MOTORS]]

  def _wait_future(self, future, timeout_sec: float = 3.0) -> bool:
    deadline = time.time() + timeout_sec
    while rclpy.ok() and not future.done() and time.time() < deadline:
      rclpy.spin_once(self, timeout_sec=0.05)
    return future.done()

  def _call_trigger(self, client, label: str) -> str:
    if not client.wait_for_service(timeout_sec=1.0):
      return f'{label}: service unavailable'
    future = client.call_async(Trigger.Request())
    if not self._wait_future(future) or future.result() is None:
      return f'{label}: call failed'
    return future.result().message

  def publish_servo(self, us: list[float]) -> None:
    msg = Float64MultiArray()
    msg.data = [float(v) for v in us[:NUM_MOTORS]]
    self.servo_pub.publish(msg)
    self.motor_us = msg.data.copy()

  def save_servo_zero(self) -> None:
    payload = {
        'motors_us': self.motor_us.copy(),
        'x': self.motor_us[LEGACY_INDICES[0]],
        'y': self.motor_us[LEGACY_INDICES[1]],
        'z': self.motor_us[LEGACY_INDICES[2]],
    }
    self.zero_offset_file.parent.mkdir(parents=True, exist_ok=True)
    self.zero_offset_file.write_text(json.dumps(payload, indent=2) + '\n')
    self.zero_us = self.motor_us.copy()
    self.zeros_updated_pub.publish(Bool(data=True))

  def paired_zero(self) -> str:
    self.save_servo_zero()
    self.publish_servo(self.zero_us)
    msgs = [
        self._call_trigger(self.capture_shape_client, 'capture_shape_zero'),
    ]
    self.zeros_updated_pub.publish(Bool(data=True))
    return ' | '.join(msgs)


class ServoGui:
  def __init__(self, ros_node: ServoGuiNode) -> None:
    self.ros = ros_node
    self.root = tk.Tk()
    self.root.title('Continuum Servo Control (6 motors)')
    self.root.geometry('540x640')
    self.root.minsize(520, 580)

    self.status_var = tk.StringVar(value='Starting...')
    self._syncing = False

    self._build()
    self.root.after(500, self._sync_from_ros)
    self.root.after(200, self._refresh_status)

  def _build(self) -> None:
    pad = {'padx': 8, 'pady': 4}

    top = ttk.LabelFrame(self.root, text='Status')
    top.pack(fill='x', **pad)
    ttk.Label(top, textvariable=self.status_var, wraplength=500).pack(anchor='w', padx=8, pady=8)

    cal = ttk.LabelFrame(self.root, text='Zero / Calibration')
    cal.pack(fill='x', **pad)
    ttk.Button(cal, text='Paired Zero (servo + shape)', command=self._paired_zero).grid(row=0, column=0, **pad)
    ttk.Button(cal, text='Save Servo Zero', command=self._save_servo_zero).grid(row=0, column=1, **pad)
    ttk.Button(cal, text='Capture Shape Zero (IMU)', command=self._capture_shape).grid(row=1, column=0, **pad)
    ttk.Button(cal, text='Redo IMU Cal (~3s)', command=self._recalibrate_imu).grid(row=1, column=1, **pad)

    servos = ttk.LabelFrame(self.root, text='Motor Control (µs)')
    servos.pack(fill='both', expand=True, **pad)
    self.servo_scales = []
    for index, pin in enumerate(MOTOR_PINS):
      ttk.Label(servos, text=f'Motor {index + 1} (pin {pin})').grid(row=index, column=0, sticky='w', **pad)
      scale = tk.Scale(
          servos, from_=MIN_US, to=MAX_US, orient='horizontal', length=300,
          command=lambda _val, i=index: self._on_servo_slider(i),
      )
      scale.set(DEFAULT_CENTER_US)
      scale.grid(row=index, column=1, **pad)
      self.servo_scales.append(scale)

    row = NUM_MOTORS
    ttk.Button(servos, text='Go To Saved Zero', command=self._go_zero).grid(row=row, column=0, **pad)
    ttk.Button(servos, text='Step -25', command=lambda: self._jog_all(-25)).grid(row=row, column=1, sticky='w', **pad)
    ttk.Button(servos, text='Step +25', command=lambda: self._jog_all(25)).grid(row=row, column=1, sticky='e', **pad)

  def _sync_from_ros(self) -> None:
    self._syncing = True
    try:
      for index, scale in enumerate(self.servo_scales):
        if index < len(self.ros.motor_us):
          scale.set(self.ros.motor_us[index])
    finally:
      self._syncing = False

  def _on_servo_slider(self, index: int) -> None:
    if self._syncing:
      return
    us = [float(s.get()) for s in self.servo_scales]
    self.ros.publish_servo(us)

  def _jog_all(self, step: float) -> None:
    us = [max(MIN_US, min(MAX_US, float(s.get()) + step)) for s in self.servo_scales]
    for scale, val in zip(self.servo_scales, us):
      scale.set(val)
    self.ros.publish_servo(us)

  def _go_zero(self) -> None:
    for scale, val in zip(self.servo_scales, self.ros.zero_us):
      scale.set(val)
    self.ros.publish_servo(self.ros.zero_us)

  def _paired_zero(self) -> None:
    us = [float(s.get()) for s in self.servo_scales]
    self.ros.motor_us = us
    self.ros.publish_servo(us)
    self.status_var.set(self.ros.paired_zero())

  def _save_servo_zero(self) -> None:
    us = [float(s.get()) for s in self.servo_scales]
    self.ros.motor_us = us
    self.ros.save_servo_zero()
    self.status_var.set(f'Servo zero saved: {us}')

  def _capture_shape(self) -> None:
    self.status_var.set(self.ros._call_trigger(self.ros.capture_shape_client, 'capture_shape_zero'))

  def _recalibrate_imu(self) -> None:
    msgs = [
        self.ros._call_trigger(self.ros.recalibrate_shape_client, 'recalibrate_shape'),
        self.ros._call_trigger(self.ros.recalibrate_twin_client, 'calibrate'),
    ]
    self.status_var.set(' | '.join(msgs))

  def _refresh_status(self) -> None:
    shape = 'ready' if self.ros.shape_ready else 'waiting'
    cmd = [f'{v:.0f}' for v in self.ros.motor_us]
    zero = [f'{v:.0f}' for v in self.ros.zero_us]
    self.status_var.set(
        f'IMU:{shape}  cmd_us:[{", ".join(cmd)}]  zero_us:[{", ".join(zero)}]'
    )
    self.root.after(200, self._refresh_status)

  def _ros_tick(self) -> None:
    rclpy.spin_once(self.ros, timeout_sec=0)
    self.root.after(50, self._ros_tick)

  def run(self) -> None:
    self.root.after(50, self._ros_tick)
    self.root.mainloop()


def main() -> None:
  rclpy.init()
  node = ServoGuiNode()
  try:
    ServoGui(node).run()
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
