# Shape tracking

This page describes how tip orientation becomes a 3D arc in RViz. The default mode uses one IMU (IMU 4 on the tip segment) and a constant-curvature kinematic model.

## Pipeline overview

```
LSM6DSV16X SFLP fusion (on Teensy)
    -> /teensy_hub/imu_rotation_data_4  (Quaternion, ~50 Hz)
        -> twin_node: calibrate q_ref, compute tip tangent
            -> constant-curvature arc (length L)
                -> /continuum/markers + TF continuum_tip
                    -> RViz
```

`shape_estimator` runs the same quaternion to tangent to shape parameter math and publishes `/continuum/shape/*` for logging. It does not drive RViz directly.

## Sensor fusion on the tip IMU

IMU 4 is configured with STMicro SFLP (Sensor Fusion Low Power) in firmware:

- Accelerometer and gyroscope at 960 Hz
- Fusion filter at 480 Hz
- Outputs include game rotation quaternion, gravity vector, gyro bias
- MMC5603 magnetometer on the IMU auxiliary I2C port aids heading

Firmware reads the FIFO for tag `SFLP_GAME_ROTATION_VECTOR` and publishes the quaternion on `/teensy_hub/imu_rotation_data_4`.

IMUs 1 through 3 publish raw accel and gyro on `imu_data_1` through `imu_data_3` at the same loop rate but without fusion quaternions. They are not used in the default single-arc tracker.

### Why fusion instead of raw gyro integration

Gyro integration drifts quickly on a soft robot where segments flex and vibrate. Accelerometer tilt alone fails under motion. The on-chip filter fuses both at high rate and is the primary orientation source for tracking.

### Software fallback

`twin_node` includes `TipOrientationEstimator`, a gravity-vector comparator with gyro bias removal and smoothing. It activates only if `use_hardware_fusion` is false. The default launch keeps hardware fusion enabled.

## Calibration

At startup the operator holds the robot straight for `calibration_duration_sec` (default 3 s). The node collects fusion quaternions `q_meas` and computes:

```
q_ref = quaternion_average({q_meas samples})
```

For each subsequent sample:

```
q_cal = q_ref^{-1} * q_meas
t_tip = normalize( rotate(q_cal, [0, 0, 1] ) )
```

`[0, 0, 1]` is world up (Z axis). The tip tangent is the body Z axis expressed in the calibrated world frame.

`shape_estimator` and `twin_node` each maintain their own `q_ref`. Both need a straight hold at startup unless you rely on only one of them.

## Shape parameters

From unit tangent `t = (t_x, t_y, t_z)` and robot length `L`:

| Symbol | Formula | Meaning |
|--------|---------|---------|
| theta | arccos(t_z) | Bend angle from vertical |
| kappa | theta / L | Curvature (constant along arc) |
| tilt_x | atan2(t_x, t_z) | Pitch-like component |
| tilt_y | atan2(t_y, t_z) | Roll-like component |
| phi | atan2(t_y, t_x) | Bend plane angle |

The four values `[tilt_x, tilt_y, kappa, phi]` form the shape state used for zeroing and optional logging. They assume the entire robot bends in one plane with uniform curvature.

## Constant-curvature arc geometry

Base is fixed at the origin with tangent `t_0 = [0, 0, 1]`. Given tip tangent `t_1` and arc length `L`:

```
theta = arccos(t_0 . t_1)
kappa = theta / L
```

Bend direction `b` lies in the plane spanned by `t_0` and `t_1`:

```
b = normalize(t_1 - (t_0 . t_1) * t_0)
```

Position at arc length `s` along the backbone:

```
p(s) = (sin(kappa*s)/kappa) * t_0 + ((1 - cos(kappa*s))/kappa) * b
```

Tangent at `s`:

```
t(s) = normalize(cos(kappa*s) * t_0 + sin(kappa*s) * b)
```

`twin_node` samples `s` from 0 to `L` in `arc_samples` steps (default 120). It splits the polyline into `num_visual_segments` (default 10) for cylinder markers.

## RViz output

| Output | Frame / topic | Content |
|--------|---------------|---------|
| Backbone | `/continuum/markers`, ns `continuum_backbone` | LINE_STRIP along arc |
| Segments | ns `continuum_segment` | Cylinders between arc subdivisions |
| Tip | ns `continuum_tip` | Red sphere at `p(L)` |
| Base | ns `continuum_base` | Grey cylinder at origin |
| TF | `world` -> `continuum_base` | Identity |
| TF | `world` -> `continuum_tip` | Tip position and orientation |

Publish rate defaults to 30 Hz.

## Assumptions and limits

1. One tip IMU defines the full backbone shape.
2. Curvature is constant from base to tip.
3. Base does not translate or rotate in the world frame.
4. Bend is planar (single arc in one plane).
5. S-curves and varying curvature along the length are not represented.

These limits motivated experimental dual-IMU work (see future-work.md). That mode exists in code but is off by default.

## Code references

| Component | Path in firmware workspace |
|-----------|---------------------------|
| Fusion read | `lib/IMU/read_LSM6DSV16X.cpp` |
| IMU publish loop | `src/main_integrated_microros.cpp` |
| Shared math | `ros2_ws/.../continuum_math.py` |
| Shape publisher | `ros2_ws/.../shape_estimator.py` |
| RViz twin | `ros2_ws/.../twin_node.py` |
