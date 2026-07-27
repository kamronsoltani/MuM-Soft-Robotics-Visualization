# Future work

Items below are not finished in the summer 2026 scope but follow from the current platform and hardware already on the bench.

## Zero pose without manual straight-hold calibration

Today, tip IMU calibration assumes the operator holds the robot vertically for a few seconds at startup. Shape zero and paired servo zero also rely on a pose the user judges by eye. That works for slow demos but breaks down when:

- Servo zeros drift slightly while the robot still looks upright.
- The operator cannot free-hold the robot during calibration.
- The system moves faster and inertial effects dominate before a visual "straight" pose is settled.

The planned direction is to define and hold a **mechanical zero** from measured tendon state, not from a visual guess.

### Tendon tension via load cells on the base

A custom base mounts **three load cells** with **pulley routing** so each tendon line passes over a measured path. The pulleys translate tendon pull into normal force on the cells. With known routing geometry, the platform can estimate **tension per tendon group** (and, with calibration, per motor line as the six-channel rig is fully characterized).

That gives a direct answer to "what is the robot doing at rest?" without asking anyone to align it by sight:

- At the stored servo zero, record the corresponding tension signature on the load cells.
- On later power-ups, command servos until tensions match that signature, not only until pulse widths match open-loop zeros.
- Use tension balance as a constraint when the IMU says the backbone is curved but the tendons still report a neutral set (or the opposite: tendons loaded but IMU near the saved reference).

This should remove the need to **visually** place the robot straight for every session. IMU calibration can then be relative to a **tension-defined neutral** rather than a hand-held vertical pose.

### Motor current sensing

**Current sensors** on the motor supply lines (in parallel with the existing PWM drive) add another layer:

- Resting bias current at the tension-defined zero.
- Spikes and sustained elevation when a tendon binds, slips, or fights another motor.
- Correlation between commanded pulse width, measured current, and load-cell tension during bends.

Together, load cells answer "how hard is each tendon pulling?" and current sensors answer "how hard is each motor working to maintain that pull?" Mismatches flag slack tendons, pulley friction, or mechanical hysteresis before they corrupt shape estimates.

### Fused state for hold and tracking

Longer term, a single state estimator would combine:

| Signal | Role |
|--------|------|
| 4× IMU (accel, gyro, tip fusion quaternion) | Backbone orientation and segment motion |
| 6× servo command / state | Actuator intent and open-loop pose |
| 3× load cell (pulley-routed tendons) | Tendon tension at the base |
| 6× motor current | Effort, saturation, and fast transients |

From that fused state:

- **Hold at zero**: a controller keeps tension signature + tip pose near the saved neutral without operator intervention.
- **Dynamic tracking**: as motion gets faster, IMU-only arcs lag and drift; tendon tension and current transients constrain the shape update rate and catch errors mocap-free.
- **Control algorithms**: the same signals feed model-based or learned controllers (Jacobian updates, residual networks, or ros-hub-style policies) once the platform leaves open-loop jogging.

Firmware work would stream load and current on new `teensy_hub` topics; host nodes would log them beside `imu_data_1` through `imu_data_4` and `servo_state_6` for calibration and replay.

## Four-IMU shape estimation

The robot carries **four** LSM6DSV16X units along the backbone (see setup.md bus table). Summer 2026 firmware streams all four at ~50 Hz; only **IMU 4** publishes a hardware fusion quaternion (`imu_rotation_data_4`). IMUs 1, 2, and 3 provide raw accel and gyro only.

### Current software

Optional dual-IMU mode (`use_dual_imu:=true`) fits two constant-curvature segments using tip fusion plus a mid-body IMU (gravity-based orientation on the mid sensor). Default RViz tracking remains **tip-only, single arc**.

### Next steps for all four IMUs

- Enable SFLP fusion on one or more body IMUs and publish `imu_rotation_data_1` through `imu_rotation_data_3` where placement allows.
- Tune `mid_imu_arc_fraction` (and eventual third segment length) to match physical sensor positions along the 10-segment backbone.
- Piecewise or spline backbone: IMU 1 near base, IMU 2/3 along the body, IMU 4 at tip, with segment lengths from CAD or calibration.
- Compare multi-IMU backbone to Qualysis or manual measurement; use tendon tension from load cells to resolve ambiguous IMU-only shapes (e.g. S-curve vs single bend).
- At speed, fuse IMU rates with tension and current derivatives so segment angles stay coherent when fusion quaternions lag.

## Integration with ros-hub

The lab `ros-hub` stack uses Qualysis, PyTorch models, and MoveIt on the combined UR10e + soro system. This visualization repo is standalone. A combined architecture could:

- Feed `/continuum/shape/state` or tip TF into `combined_control` for model validation.
- Replace or augment mocap for tip pose when the camera view is occluded.
- Log synchronized rosbags with `bens_soro` Qualysis topics, `teensy_hub` IMU topics, and (later) tendon force and motor current for dataset building.

## Actuator to shape characterization

`calibration_logger` and `fit_servo_jacobian` in `continuum_twin` support offline fitting of a Jacobian from servo deltas to shape deltas. The logging workflow remains useful to quantify how the six tendons affect tip shape. Future runs should include **load-cell tension and motor current** in the same CSV so Jacobians separate geometric shape from effort and slack.

## Visualization

- Bent segment STL meshes (`use_bent_segment_meshes`) for a less abstract RViz model.
- CAD mesh overlay at the base (`cad_mesh_uri` parameter), including the load-cell pulley base when meshed.
- Record rosbags (`imu_rotation_data_4`, `imu_data_1` through `imu_data_3`, `servo_cmd_6`, `continuum/markers`, future force/current topics) for replay and paper figures.

## Hardware and firmware

- Confirm reliable PWM on all six pins after wiring changes.
- Integrate load-cell amplifiers and current sense front ends on the Teensy or a secondary MCU; time-align samples with the existing IMU timer.
- Consider Ethernet micro-ROS transport to match ros-hub docker agent (`udp4 --port 8888`) instead of USB serial.
- Expand micro-ROS entity limits if more publishers are needed for four fusion quaternions plus six currents plus three forces.

## Validation methodology

For a research publication, planned evaluations could include:

- Static poses: compare tip tangent from IMU to Qualysis rigid body on the end segment.
- Dynamic bends: time-aligned backbone vs mocap centerline; add tension and current during acceleration phases.
- Repeatability of **tension-defined zero** vs hand-held IMU calibration across sessions.
- Latency budget: fusion rate, ROS publish, RViz render (target under 50 ms perceived lag).
- Fast motion: IMU-only vs IMU + tendon force + current fusion error under the same servo commands.

## Documentation and repository layout

- Example rosbags and figure scripts under `useful_scripts/`, similar to ros-hub.
- Citation and TUHH report PDF in `docs/report/`.
- Wiring notes for load-cell pulley base and current sense shunts in `docs/hardware/`.
