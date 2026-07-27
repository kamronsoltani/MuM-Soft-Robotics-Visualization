# Running the visualization

This guide covers the RViz digital twin driven by the tip IMU. No servo commands are required for visualization alone.

## Launch

```bash
source /opt/ros/jazzy/setup.bash
source "<path-to>/Visualization IMU Test/ros2_ws/install/setup.bash"
ros2 launch continuum_twin twin.launch.py
```

RViz opens with the continuum display configured in `continuum_twin/config/continuum_twin.rviz`. Fixed frame is `world`.

### Launch parameters

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `robot_length_m` | 0.1905 | Physical arc length (10 segments x 0.75 in) |
| `visual_length_scale` | 0.5 | Scales arc in RViz for readability |
| `robot_radius_m` | 0.012 | Backbone and segment thickness |
| `tip_imu_index` | 3 | Zero-based index; topic suffix is 4 |

Example with full-scale length:

```bash
ros2 launch continuum_twin twin.launch.py robot_length_m:=0.1905 visual_length_scale:=1.0
```

## Calibration

On startup, hold the robot in a straight vertical pose for about three seconds. The `twin_node` averages tip fusion quaternions during this window and stores a reference orientation `q_ref`. All later measurements are expressed relative to this pose.

While calibrating, RViz shows a yellow text marker: "Hold robot straight: calibrating IMUs...". When calibration finishes, the backbone should track tip motion.

To force recalibration without restarting:

```bash
ros2 service call /calibrate std_srvs/srv/Trigger
```

Then hold straight again for three seconds.

## What you should see

- Grey base cylinder at the origin
- White backbone line following tip orientation
- Grey segment cylinders along the arc (10 by default)
- Red sphere at the computed tip position
- HUD text with viz and shape estimator status

The twin does not read servo positions. It infers shape from IMU orientation only.

## Optional: shape estimator node

`shape_estimator` publishes numeric shape state on separate topics. It is not required for RViz but useful for logging or downstream tools.

```bash
ros2 run continuum_twin shape_estimator
```

Topics:

- `/continuum/shape/state`
- `/continuum/shape/delta` (relative to saved shape zero)
- `/continuum/shape/tangent`
- `/continuum/shape/calibrated`

Capture a shape zero (vertical reference for delta):

```bash
ros2 service call /capture_shape_zero std_srvs/srv/Trigger
```

Saved to `~/.continuum_shape_zero.json`.

## Verify IMU data

```bash
ros2 topic echo /teensy_hub/imu_rotation_data_4
ros2 topic hz /teensy_hub/imu_rotation_data_4
```

Fusion quaternion should update near 50 Hz. If the topic is silent, check the agent, replug USB, and confirm four IMU blinks at boot.

## Troubleshooting

**Backbone stays vertical while you bend the robot**

- Calibration may not have finished. Hold straight, wait, then bend slowly.
- `imu_rotation_data_4` may not be publishing. Check `ros2 topic list`.
- Tip IMU may have failed init. Power cycle and count boot blinks.

**RViz shows nothing**

- Confirm `continuum/markers` is publishing: `ros2 topic echo /continuum/markers --once`
- Check fixed frame is `world` in RViz.

**Twin and physical robot disagree**

- The model assumes constant curvature over the full length from a fixed vertical base. Real soro can form S-curves that a single arc cannot represent.
- `visual_length_scale` only affects display size, not the math.
