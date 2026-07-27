#!/usr/bin/env python3
"""Keyboard teleop + live calibration controls (no restart needed)."""

from __future__ import annotations

import json
import queue
import select
import sys
import termios
import threading
import tty
from pathlib import Path

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger


HELP = """
Continuum keyboard controls
  MOTORS
    q / a : motor 1 (pin 2)  up / down
    w / s : motor 2 (pin 4)  up / down
    e / d : motor 3 (pin 6)  up / down
    space : go to saved servo zero

  CALIBRATION (no restart needed)
    p     : PAIRED ZERO — save servo zero + shape zero (use when vertical)
    z     : save servo zero only
    c     : save shape zero only (current IMU upright reference)
    i     : redo IMU calibration (hold straight ~3 s)
    t     : toggle damping on/off

  OTHER
    r     : reset to factory 1500 us
    h     : help
    x     : quit

Run in its own terminal:
  ros2 run continuum_twin servo_keyboard
"""


class ServoKeyboard(Node):
    def __init__(self) -> None:
        super().__init__('servo_keyboard')
        self.declare_parameter('servo_cmd_topic', '/teensy_hub/servo_cmd_us')
        self.declare_parameter('servo_state_topic', '/teensy_hub/servo_state_us')
        self.declare_parameter('factory_center_us', 1500.0)
        self.declare_parameter('min_us', 900.0)
        self.declare_parameter('max_us', 2100.0)
        self.declare_parameter('step_us', 25.0)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter(
            'zero_offset_file',
            str(Path.home() / '.continuum_servo_zero.json'),
        )

        cmd_topic = str(self.get_parameter('servo_cmd_topic').value)
        state_topic = str(self.get_parameter('servo_state_topic').value)
        self.factory_center_us = float(self.get_parameter('factory_center_us').value)
        self.min_us = float(self.get_parameter('min_us').value)
        self.max_us = float(self.get_parameter('max_us').value)
        self.step_us = float(self.get_parameter('step_us').value)
        self.zero_offset_file = Path(str(self.get_parameter('zero_offset_file').value))
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        self.zero = Vector3(
            x=self.factory_center_us,
            y=self.factory_center_us,
            z=self.factory_center_us,
        )
        self.command = Vector3(
            x=self.factory_center_us,
            y=self.factory_center_us,
            z=self.factory_center_us,
        )
        self._state_synced = False
        self._running = True
        self._damping_enabled = False
        self._key_queue: queue.Queue[str] = queue.Queue()

        self.load_zero_offsets()
        self.publisher = self.create_publisher(Vector3, cmd_topic, 10)
        self.hold_publisher = self.create_publisher(Vector3, '/continuum/damping/hold_us', 10)
        self.zeros_updated_pub = self.create_publisher(Bool, '/continuum/calibration/zeros_updated', 10)
        self.create_subscription(Vector3, state_topic, self._state_callback, 10)
        self.create_subscription(Bool, '/continuum/damping/enabled', self._damping_status_callback, 10)
        self.create_timer(1.0 / publish_rate_hz, self._publish_timer_callback)

        self.capture_shape_client = self.create_client(Trigger, '/capture_shape_zero')
        self.recalibrate_shape_client = self.create_client(Trigger, '/recalibrate_shape')
        self.recalibrate_twin_client = self.create_client(Trigger, '/calibrate')
        self.reload_damping_client = self.create_client(Trigger, '/reload_damping_jacobian')
        self.reload_kinematics_client = self.create_client(Trigger, '/reload_servo_jacobian')
        self.reload_servo_zero_client = self.create_client(Trigger, '/reload_servo_zero')
        self.enable_damping_client = self.create_client(SetBool, '/enable_damping')

        self.get_logger().info(f'Publishing servo commands on {cmd_topic}')
        self.get_logger().info(f'Zero offsets file: {self.zero_offset_file}')
        self.print_status()
        print(HELP)

    def clamp(self, value: float) -> float:
        return max(self.min_us, min(self.max_us, value))

    def load_zero_offsets(self) -> None:
        if not self.zero_offset_file.exists():
            return

        try:
            data = json.loads(self.zero_offset_file.read_text())
            self.zero.x = float(data['x'])
            self.zero.y = float(data['y'])
            self.zero.z = float(data['z'])
            self.get_logger().info(
                f'Loaded saved zero: x={self.zero.x:.0f} y={self.zero.y:.0f} z={self.zero.z:.0f}'
            )
        except (OSError, KeyError, TypeError, ValueError) as exc:
            self.get_logger().warn(f'Could not load zero offsets: {exc}')

    def save_zero_offsets(self) -> None:
        payload = {'x': self.zero.x, 'y': self.zero.y, 'z': self.zero.z}
        try:
            self.zero_offset_file.parent.mkdir(parents=True, exist_ok=True)
            self.zero_offset_file.write_text(json.dumps(payload, indent=2) + '\n')
            self.get_logger().info(f'Saved zero offsets to {self.zero_offset_file}')
        except OSError as exc:
            self.get_logger().warn(f'Could not save zero offsets: {exc}')

    def _notify_zeros_updated(self) -> None:
        self.zeros_updated_pub.publish(Bool(data=True))

    def _call_trigger(self, client, label: str) -> bool:
        if not client.wait_for_service(timeout_sec=0.8):
            self.get_logger().warn(f'Service unavailable: {label}')
            return False
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if not future.done() or future.result() is None:
            self.get_logger().warn(f'Service call failed: {label}')
            return False
        result = future.result()
        self.get_logger().info(f'{label}: {result.message}')
        return bool(result.success)

    def _set_damping(self, enabled: bool) -> None:
        if not self.enable_damping_client.wait_for_service(timeout_sec=0.8):
            self.get_logger().warn(
                'Damping unavailable — launch with twin_damped.launch.py or calibration.launch.py'
            )
            return
        request = SetBool.Request()
        request.data = enabled
        future = self.enable_damping_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.done() and future.result() is not None:
            self._damping_enabled = enabled
            self.get_logger().info(f'Damping {"ON" if enabled else "OFF"}')

    def _damping_status_callback(self, msg: Bool) -> None:
        self._damping_enabled = bool(msg.data)

    def _state_callback(self, msg: Vector3) -> None:
        if self._state_synced:
            return
        self.command.x = msg.x
        self.command.y = msg.y
        self.command.z = msg.z
        self._state_synced = True
        self.get_logger().info(
            f'Synced to current servo state: x={msg.x:.0f} y={msg.y:.0f} z={msg.z:.0f}'
        )

    def rel(self, axis: str) -> float:
        if axis == 'x':
            return self.command.x - self.zero.x
        if axis == 'y':
            return self.command.y - self.zero.y
        return self.command.z - self.zero.z

    def print_status(self) -> None:
        self.get_logger().info(
            'zero_us: '
            f'x={self.zero.x:.0f} y={self.zero.y:.0f} z={self.zero.z:.0f} | '
            'cmd_us: '
            f'x={self.command.x:.0f} y={self.command.y:.0f} z={self.command.z:.0f} | '
            'rel_us: '
            f'x={self.rel("x"):+.0f} y={self.rel("y"):+.0f} z={self.rel("z"):+.0f}'
        )

    def publish_command(self) -> None:
        self.command.x = self.clamp(self.command.x)
        self.command.y = self.clamp(self.command.y)
        self.command.z = self.clamp(self.command.z)
        if self._damping_enabled:
            self.hold_publisher.publish(self.command)
        else:
            self.publisher.publish(self.command)

    def _publish_timer_callback(self) -> None:
        self.publish_command()

    def process_pending_keys(self) -> bool:
        while not self._key_queue.empty():
            key = self._key_queue.get_nowait()
            if not self.handle_key(key):
                return False
        return True

    def set_zero_here(self) -> None:
        self.zero.x = self.command.x
        self.zero.y = self.command.y
        self.zero.z = self.command.z
        self.save_zero_offsets()
        self._notify_zeros_updated()
        self.get_logger().info('Servo zero saved.')

    def _reload_all_zeros(self) -> None:
        if not self._call_trigger(self.reload_damping_client, 'reload_damping_jacobian'):
            self.get_logger().warn('Damping node not running — reload skipped.')
        if not self._call_trigger(self.reload_kinematics_client, 'reload_servo_jacobian'):
            self.get_logger().warn('Kinematics reload skipped.')
        self._call_trigger(self.reload_servo_zero_client, 'reload_servo_zero')

    def capture_paired_zero(self) -> None:
        self.set_zero_here()
        self.go_to_zero()
        self.publish_command()
        self._call_trigger(self.capture_shape_client, 'capture_shape_zero')
        self._reload_all_zeros()
        self._notify_zeros_updated()
        self.get_logger().info('Paired zero saved (servo + shape). Damping will use this pose.')

    def reset_zero_to_factory(self) -> None:
        self.zero.x = self.factory_center_us
        self.zero.y = self.factory_center_us
        self.zero.z = self.factory_center_us
        self.command.x = self.factory_center_us
        self.command.y = self.factory_center_us
        self.command.z = self.factory_center_us
        self.save_zero_offsets()
        self._notify_zeros_updated()

    def go_to_zero(self) -> None:
        self.command.x = self.zero.x
        self.command.y = self.zero.y
        self.command.z = self.zero.z

    def redo_imu_calibration(self) -> None:
        self._call_trigger(self.recalibrate_shape_client, 'recalibrate_shape')
        self._call_trigger(self.recalibrate_twin_client, 'calibrate')

    def handle_key(self, key: str) -> bool:
        if key == 'q':
            self.command.x += self.step_us
        elif key == 'a':
            self.command.x -= self.step_us
        elif key == 'w':
            self.command.y += self.step_us
        elif key == 's':
            self.command.y -= self.step_us
        elif key == 'e':
            self.command.z += self.step_us
        elif key == 'd':
            self.command.z -= self.step_us
        elif key == ' ':
            self.go_to_zero()
        elif key == 'p':
            self.capture_paired_zero()
            return True
        elif key == 'z':
            self.set_zero_here()
            return True
        elif key == 'c':
            self._call_trigger(self.capture_shape_client, 'capture_shape_zero')
            return True
        elif key == 'i':
            self.redo_imu_calibration()
            return True
        elif key == 't':
            self._set_damping(not self._damping_enabled)
            return True
        elif key == 'r':
            self.reset_zero_to_factory()
        elif key == 'h':
            print(HELP)
            return True
        elif key in ('x', '\x03'):
            self._set_damping(False)
            return False
        else:
            return True

        self.print_status()
        return True


def _keyboard_reader(key_queue: queue.Queue[str], stop_event: threading.Event) -> None:
    while not stop_event.is_set():
        ready, _, _ = select.select([sys.stdin], [], [], 0.1)
        if not ready:
            continue
        key = sys.stdin.read(1)
        if key:
            key_queue.put(key)


def main() -> None:
    if not sys.stdin.isatty():
        print(
            'ERROR: servo_keyboard needs an interactive terminal (TTY).\n'
            'Run: ros2 run continuum_twin servo_keyboard',
            file=sys.stderr,
        )
        raise SystemExit(1)

    rclpy.init()
    node = ServoKeyboard()
    stop_event = threading.Event()
    reader = threading.Thread(
        target=_keyboard_reader,
        args=(node._key_queue, stop_event),
        daemon=True,
    )

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        reader.start()
        while rclpy.ok() and node._running:
            if not node.process_pending_keys():
                break
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        stop_event.set()
        reader.join(timeout=0.2)
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
