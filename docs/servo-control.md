# Servo control

This page describes the actuator path from ROS 2 commands to PWM on the Teensy.

## Architecture

```
tuning_gui (or ros2 topic pub)
    -> /teensy_hub/servo_cmd_6  (Float64MultiArray, 6 x float, microseconds)
        -> micro-ROS subscriber on Teensy
            -> ServoControl per pin (300 Hz PWM, 15-bit)
                -> DS20 servos
    <- /teensy_hub/servo_state_6  (echo of commanded widths)
```

There is no closed-loop feedback from encoders or IMU into the servo command path. Commands are feedforward pulse widths.

## Firmware behavior

Node name: `continuum_integrated_node`, namespace `teensy_hub`.

On each `servo_cmd_6` message, firmware copies up to six values into `servo_cmd_6_data[]` and calls `set_pulse_length()` on each motor. Values outside 900 to 2100 us are clamped in `ServoControl`.

`servo_state_6` is published on the same 20 ms timer as IMU data (50 Hz). Values reflect the last commanded pulse width, not measured tendon displacement.

### Legacy Vector3 topic

`/teensy_hub/servo_cmd_us` accepts `geometry_msgs/Vector3` where `x`, `y`, `z` map to motors on pins 2, 4, 6 (indices 1, 3, 5). Other motors hold their previous values when only this topic is used. The six-motor GUI avoids this partial-update behavior.

## Motor and pin map

| GUI motor | Firmware index | Teensy pin | Legacy Vector3 field |
|-----------|----------------|------------|----------------------|
| 1 | 0 | 1 | (none) |
| 2 | 1 | 2 | x |
| 3 | 2 | 3 | (none) |
| 4 | 3 | 4 | y |
| 5 | 4 | 5 | (none) |
| 6 | 5 | 6 | z |

The original soro build used three tendons on pins 2, 4, 6. The summer hardware adds three more on pins 1, 3, 5.

## PWM implementation

`lib/SERVO/servo_control.cpp` drives servos with `analogWrite` at 300 Hz and 15-bit resolution. `init_all_servos()` in `servo_cfg.cpp` sets board-level PWM once at startup and initializes pins in an order that avoids Teensy FlexPWM conflicts on pin 1.

Center pulse: 1500 us. Safe jog range in the GUI: 900 to 2100 us.

## ROS 2 GUI node

`tuning_gui` (`continuum_twin/tuning_gui.py`):

- Publishes `Float64MultiArray` on `/teensy_hub/servo_cmd_6`
- Subscribes to `/teensy_hub/servo_state_6` for status display
- Loads and saves `~/.continuum_servo_zero.json`
- Can call shape services when `shape_estimator` is running

The GUI runs `rclpy.spin_once` inside a Tk `after()` loop to avoid executor conflicts.

## Zero calibration workflow

1. Jog all six motors until the robot is in the desired straight or operating neutral pose.
2. **Save Servo Zero** writes pulse widths to disk.
3. Optionally **Capture Shape Zero** so IMU shape state matches the same pose.
4. **Paired Zero** does both in one step.

On later sessions, **Go To Saved Zero** commands all six motors back to the stored widths.

Shape zero is stored separately in `~/.continuum_shape_zero.json` and used by `shape_estimator` for delta output. It does not affect the RViz arc unless you use shape topics for analysis.

## Command examples

Center all motors:

```bash
ros2 topic pub --once /teensy_hub/servo_cmd_6 std_msgs/msg/Float64MultiArray \
  "{data: [1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0]}"
```

Move only motor 2 (pin 2, index 1):

```bash
ros2 topic pub --once /teensy_hub/servo_cmd_6 std_msgs/msg/Float64MultiArray \
  "{data: [1500.0, 1300.0, 1500.0, 1500.0, 1500.0, 1500.0]}"
```

Monitor:

```bash
ros2 topic hz /teensy_hub/servo_state_6
```

## Relation to lab ros-hub control

The `ros-hub` `soft_control` and `combined_control` packages command servos through learned models and Qualysis feedback. This project replaces that inference path with direct microsecond commands for bring-up, characterization, and twin validation. The same `teensy_hub` namespace naming is kept where possible so topics stay familiar across lab stacks.

## Code references

| Component | Path |
|-----------|------|
| Integrated firmware | `src/main_integrated_microros.cpp` |
| Servo library | `lib/SERVO/` |
| GUI | `ros2_ws/.../tuning_gui.py` |
| Keyboard teleop (3 motor) | `ros2_ws/.../servo_keyboard.py` |
