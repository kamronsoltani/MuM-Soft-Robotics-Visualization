# MuM Soft Robotics Visualization

Summer research project, TUHH 2026.

On-robot sensing and visualization for the MuM soft continuum robot (soro): four IMUs, six tendon servos, micro-ROS on a Teensy 4.1, and a ROS 2 Jazzy digital twin in RViz. This repository contains the **firmware**, **ROS 2 package**, and **documentation** in one place.

## Demo: Physical Robot and RViz Twin

![Side-by-side tracking demo](media/twin.gif)

Left: physical robot. Right: RViz digital twin driven by IMU tracking.

---

## Navigation

| Section | Link |
|---------|------|
| Quick start | [below](#quick-start) |
| Documentation | [docs/](docs/) |
| Firmware (Teensy) | [src/](src/), [lib/](lib/), [platformio.ini](platformio.ini) |
| ROS 2 package | [ros2_ws/src/continuum_twin/](ros2_ws/src/continuum_twin/) |
| Future work | [docs/future-work.md](docs/future-work.md) |
| Acknowledgements | [below](#acknowledgements) |

### Documentation

| Guide | What it covers |
|-------|----------------|
| [docs/setup.md](docs/setup.md) | Prerequisites, firmware flash, micro-ROS agent, `colcon build` |
| [docs/running-visualization.md](docs/running-visualization.md) | RViz twin launch, IMU calibration, troubleshooting |
| [docs/running-servo-control.md](docs/running-servo-control.md) | Six-motor GUI, topics, zero workflow |
| [docs/tracking.md](docs/tracking.md) | Tip fusion, constant-curvature math, shape pipeline |
| [docs/servo-control.md](docs/servo-control.md) | PWM mapping, pin table, firmware topics |
| [docs/future-work.md](docs/future-work.md) | Four-IMU fusion, load cells, current sensing, ros-hub |

### Source code map

```
MuM-Soft-Robotics-Visualization/
├── platformio.ini                 # default build (integrated firmware)
├── platformio_integrated.ini      # Teensy: 4 IMUs + 6 servos
├── continuum.meta                 # micro-ROS memory limits
├── include/microros_clock_stub.h  # host-side micro-ROS build helper
├── scripts/patch_microros.py      # applied before firmware build
│
├── src/
│   ├── main_integrated_microros.cpp   # primary firmware (IMU + servos)
│   └── main_servo_microros.cpp        # servo-only variant
│
├── lib/
│   ├── IMU/                       # LSM6DSV16X driver, fusion readout
│   └── SERVO/                     # PWM servo control (pins 1–6)
│
└── ros2_ws/src/continuum_twin/
    ├── continuum_twin/
    │   ├── twin_node.py           # RViz digital twin
    │   ├── shape_estimator.py     # /continuum/shape/* topics
    │   ├── tuning_gui.py          # six-motor slider GUI
    │   ├── continuum_math.py      # arc / quaternion math
    │   └── …                      # calibration, keyboard teleop, etc.
    ├── launch/
    │   ├── twin.launch.py         # RViz visualization (default)
    │   ├── twin_servo.launch.py
    │   └── calibration.launch.py
    ├── config/continuum_twin.rviz
    └── urdf/
```

**Common ROS 2 commands** (after [setup](docs/setup.md)):

```bash
ros2 launch continuum_twin twin.launch.py          # visualization
ros2 run continuum_twin tuning_gui                 # servo GUI
ros2 run continuum_twin shape_estimator            # shape topics
```

---

## Hardware summary

- MuM soft continuum robot (soro) with tendon actuation
- Teensy 4.1 hub (USB serial micro-ROS)
- 4× LSM6DSV16X IMUs (tip IMU uses on-chip SFLP fusion)
- 6× DS20-style tendon servos on pins 1 through 6
- Host PC running ROS 2 Jazzy

---

## Quick start

**1. Flash firmware** (repo root):

```bash
pio run -e teensy41_eth --target upload
```

**2. Start micro-ROS agent** (replug USB once if the agent was already running):

```bash
sudo docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -v6
```

**3. Build and launch visualization**:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select continuum_twin
source install/setup.bash
ros2 launch continuum_twin twin.launch.py
```

Hold the robot straight for about three seconds at startup so the tip IMU can calibrate. For servos, see [docs/running-servo-control.md](docs/running-servo-control.md).

---

## Relation to ros-hub

The lab [ros-hub](https://github.com/HippoCampusRobotics) stack controls soro with Qualysis motion capture and PyTorch models on the combined UR10e + soft robot system. This project is complementary: IMU-based shape tracking and a direct servo bus without mocap or learned controllers. See [docs/future-work.md](docs/future-work.md) for integration ideas.

---

## Acknowledgements

This project was carried out during summer 2026 at the Hamburg University of Technology (TUHH) with support from the University of California, Berkeley.

**Institutions**

- TUHH Institute of Mechanics and Ocean Engineering (MuM), host lab and soft robotics testbed
- MuM Soft Robotics group, soft robotics platform access and electronics integration
- University of California, Berkeley, academic home institution and summer research support

**People**

- Malte Grube, supervision, technical guidance, and integration with the MuM and ros-hub control stack
- MuM lab members, hardware bring-up, tendon routing, and lab infrastructure
- Marc Andre for the delicious bbq

**Author**

Kamron Soltani — [UC Berkeley](https://www.berkeley.edu), [TUHH MuM Soft Robotics](https://www.tuhh.de/mum), summer 2026.
