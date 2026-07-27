# Future work

Items below are not finished in the summer 2026 scope but follow naturally from the current platform.

## Multi-IMU shape estimation

The codebase includes an optional dual-IMU mode (`use_dual_imu:=true`) that fits two constant-curvature segments: base to a mid IMU, then mid IMU to tip. This can approximate S-curves better than a single arc. It was tested with IMU 2 or IMU 3 as the mid sensor using gravity-based orientation (no fusion quaternion on mid IMUs). Default operation remains tip-only.

Next steps:

- Enable SFLP fusion on a mid-segment IMU in firmware and publish `imu_rotation_data_N` for that sensor.
- Tune `mid_imu_arc_fraction` to match physical IMU placement along the backbone.
- Compare dual-arc RViz model against Qualysis or manual measurement.

## Integration with ros-hub

The lab `ros-hub` stack uses Qualysis, PyTorch models, and MoveIt on the combined UR10e + soro system. This visualization repo is standalone. A combined architecture could:

- Feed `/continuum/shape/state` or tip TF into `combined_control` for model validation.
- Replace or augment mocap for tip pose when the camera view is occluded.
- Log synchronized rosbags with `bens_soro` Qualysis topics and `teensy_hub` IMU topics for dataset building.

## Actuator to shape characterization

`calibration_logger` and `fit_servo_jacobian` exist in `continuum_twin` for offline fitting of a 4x3 Jacobian mapping servo deltas to shape deltas. This was built for an IMU feedback controller that is out of scope for this write-up. The logging workflow remains useful to quantify how the six tendons affect tip shape for future controllers or model training.

## Use of IMUs 1 through 3

Four IMUs are mounted but only the tip fusion quaternion drives the twin. Distributed shape reconstruction (piecewise segments, spline backbone, or learning-based fusion) would use the spare IMUs and likely need per-segment length priors.

## Visualization

- Bent segment STL meshes (`use_bent_segment_meshes`) for a less abstract RViz model.
- CAD mesh overlay at the base (`cad_mesh_uri` parameter).
- Record standard rosbags (`imu_rotation_data_4`, `servo_cmd_6`, `continuum/markers`) for replay and paper figures.

## Hardware and firmware

- Confirm reliable PWM on all six pins after wiring changes.
- Consider Ethernet micro-ROS transport to match ros-hub docker agent (`udp4 --port 8888`) instead of USB serial.
- Expand micro-ROS entity limits if more subscriptions or services are needed on one node.

## Validation methodology

For a research publication, planned evaluations could include:

- Static poses: compare tip tangent from IMU to Qualysis rigid body on the end segment.
- Dynamic bends: time-aligned backbone vs mocap centerline or labeled joint positions.
- Repeatability of paired zero calibration across sessions.
- Latency budget: fusion rate, ROS publish, RViz render (target under 50 ms perceived lag).

## Documentation and repository layout

This repo may later add:

- Link or submodule to the firmware workspace once split from the private development tree.
- Example rosbag and figure scripts under `useful_scripts/`, similar to ros-hub.
- Citation and TUHH report PDF in `docs/report/`.
