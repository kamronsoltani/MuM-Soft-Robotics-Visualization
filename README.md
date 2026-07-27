# MuM Soft Robotics Visualization

Summer research project, TUHH 2026.

This repository holds the firmware, ROS 2 package, and documentation for the on-robot sensing and visualization platform for the MuM soft continuum robot (soro). The system streams IMU data and servo commands over ROS 2, estimates tip shape from a fused orientation quaternion, and renders a real-time digital twin in RViz. Six tendon servos can be commanded independently from a host PC.

## Repository layout

```
MuM-Soft-Robotics-Visualization/
  src/main_integrated_microros.cpp   # Teensy firmware (IMU + servos)
  platformio_integrated.ini
  lib/SERVO/  lib/IMU/
  ros2_ws/src/continuum_twin/        # RViz twin, shape estimator, GUI
  docs/
```

## Contents

| Document | Description |
|----------|-------------|
| [docs/setup.md](docs/setup.md) | Firmware, micro-ROS agent, ROS workspace build |
| [docs/running-visualization.md](docs/running-visualization.md) | Launch RViz twin, IMU calibration |
| [docs/running-servo-control.md](docs/running-servo-control.md) | Six-motor GUI and topic commands |
| [docs/tracking.md](docs/tracking.md) | Sensor fusion, shape math, visualization pipeline |
| [docs/servo-control.md](docs/servo-control.md) | Actuator mapping, firmware topics, zero files |
| [docs/future-work.md](docs/future-work.md) | Planned extensions and lab integration |

## Hardware summary

- (MuM) Soft robotics platform
- Teensy 4.1 hub
- 4x LSM6DSV16X IMUs (tip IMU uses on-chip fusion)
- 6x DS20-style tendon servos on pins 1 through 6
- USB serial link to host running ROS 2 Jazzy

## Quick start

```bash
# Terminal 1: micro-ROS agent (after Teensy is plugged in, replug once agent is running)
sudo docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -v6

# Terminal 2: build once, then launch visualization
cd MuM-Soft-Robotics-Visualization/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select continuum_twin
source install/setup.bash
ros2 launch continuum_twin twin.launch.py
```

Hold the robot straight for about three seconds at startup so the tip IMU can calibrate.

## Relation to ros-hub

The lab `ros-hub` stack controls soro with Qualysis motion capture and PyTorch models on the combined UR10e + soft robot system. This project is complementary: it provides IMU-based shape tracking and a direct servo bus without mocap or learned controllers. See [docs/future-work.md](docs/future-work.md) for how the two may be combined later.

## Author

Kamron Soltani, UC Berkeley, TUHH Soft Robotics (MuM), summer 2026.
