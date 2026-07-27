# Running servo control

Six tendon motors are commanded over ROS 2. Control is open loop: the host sends target pulse widths and the Teensy applies PWM.

## GUI

```bash
source /opt/ros/jazzy/setup.bash
source "<path-to>/Visualization IMU Test/ros2_ws/install/setup.bash"
ros2 run continuum_twin tuning_gui
```

The window has six sliders (Motors 1 through 6, pins 1 through 6), range 900 to 2100 microseconds. Moving a slider publishes immediately to `/teensy_hub/servo_cmd_6`.

### Calibration buttons

| Button | Action |
|--------|--------|
| Paired Zero (servo + shape) | Saves current slider values as servo zero, commands that pose, captures IMU shape zero |
| Save Servo Zero | Writes `~/.continuum_servo_zero.json` only |
| Capture Shape Zero (IMU) | Calls `/capture_shape_zero` on shape_estimator |
| Redo IMU Cal (~3s) | Restarts tip IMU straight-hold calibration |
| Go To Saved Zero | Moves all sliders and servos to saved zero |

For paired zero to capture shape, `shape_estimator` must be running:

```bash
ros2 run continuum_twin shape_estimator
```

### Typical session

1. Start micro-ROS agent and confirm firmware is running.
2. Start `shape_estimator` if you want shape zero capture.
3. Start `tuning_gui`.
4. Jog motors to a straight vertical pose you consider neutral.
5. Click **Paired Zero** or save servo and shape zero separately.
6. Jog individual motors to test motion.

## Topic interface

Command all six motors:

```bash
ros2 topic pub --once /teensy_hub/servo_cmd_6 std_msgs/msg/Float64MultiArray \
  "{data: [1500.0, 1500.0, 1500.0, 1500.0, 1500.0, 1500.0]}"
```

Read commanded state:

```bash
ros2 topic echo /teensy_hub/servo_state_6
```

Array index `i` maps to Motor `i+1` on pin `i+1`.

### Legacy three-motor topic

Firmware still accepts `/teensy_hub/servo_cmd_us` as `geometry_msgs/Vector3` for pins 2, 4, and 6 (array indices 1, 3, 5). The GUI uses the six-motor topic instead.

## Keyboard teleop (three motors)

For the original three tendons on pins 2, 4, 6:

```bash
ros2 run continuum_twin servo_keyboard
```

Run in its own terminal. Keys `q/a`, `w/s`, `e/d` adjust the three legacy motors. Space returns to saved zero.

## Zero file format

`~/.continuum_servo_zero.json`:

```json
{
  "motors_us": [1500, 1500, 1500, 1500, 1500, 1500],
  "x": 1500,
  "y": 1500,
  "z": 1500
}
```

`motors_us` is the full six-motor pose. `x`, `y`, `z` are the legacy values for pins 2, 4, 6.

## Running visualization and servos together

Terminal 1: micro-ROS agent

Terminal 2:

```bash
ros2 launch continuum_twin twin.launch.py
```

Terminal 3:

```bash
ros2 run continuum_twin tuning_gui
```

Optional terminal 4:

```bash
ros2 run continuum_twin shape_estimator
```

Bending the robot with the GUI should update both physical pose and RViz backbone if the tip IMU moves with the end segment.

## Troubleshooting

**Sliders move but motors do not**

- Rebuild `continuum_twin` (see setup.md).
- Confirm `ros2 topic echo /teensy_hub/servo_cmd_6` updates when you move a slider.
- Confirm agent is running and Teensy LED is off after boot.

**One motor unresponsive**

- Check wiring on that pin. Pin 1 (Motor 1) has had PWM init issues in earlier firmware; reflash integrated firmware if needed.

**State topic does not match sliders**

- `servo_state_6` reports commanded width from firmware, not encoder feedback. Sliders may resync from state on a slow timer in the GUI status bar.
