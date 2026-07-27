# Setup

## Prerequisites

- Ubuntu with ROS 2 Jazzy
- Docker (for micro-ROS agent)
- PlatformIO (for Teensy firmware)
- Teensy 4.1 with soft robot electronics connected

## Firmware

The integrated firmware builds IMU streaming and six-channel servo control in one binary.

Firmware sources are at the repo root:

```
src/main_integrated_microros.cpp
platformio_integrated.ini
lib/SERVO/
lib/IMU/
```

Build and flash (from repo root):

```bash
cd MuM-Soft-Robotics-Visualization
pio run -e teensy41_eth --target upload
```

The project includes `include/microros_clock_stub.h`. On the first firmware build, PlatformIO applies `scripts/patch_microros.py` so the micro-ROS cross-build can compile on Linux.

If micro-ROS fails with `clock_gettime`, delete `.pio` and rebuild:

```bash
rm -rf .pio
pio run -e teensy41_eth --target upload
```

After changing `continuum.meta` (micro-ROS memory limits), do a clean build:

```bash
pio run -e teensy41_eth --project-conf platformio_integrated.ini -t clean
pio run -e teensy41_eth --target upload
```

### Boot behavior

On power-up the firmware centers all servos, initializes I2C and four IMUs, waits for the micro-ROS agent, then blinks the onboard LED once per IMU that initialized successfully. Four blinks followed by LED off means all IMUs are ready. Rapid continuous blinking indicates a micro-ROS setup failure (often subscription limit or agent not running).

## micro-ROS agent

The Teensy talks to the host over USB serial. Start the agent before or immediately after plugging in the board. If the agent was already running when you plugged in, unplug and replug USB once.

```bash
sudo docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0 -v6
```

Confirm topics appear:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep teensy_hub
```

Expected topics include `imu_data_1` through `imu_data_4`, `imu_rotation_data_4`, `servo_cmd_6`, and `servo_state_6`.

## ROS 2 workspace

The `continuum_twin` package holds visualization, shape estimation, and the servo GUI.

```bash
cd MuM-Soft-Robotics-Visualization/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select continuum_twin
source install/setup.bash
```

If the GUI publishes commands but servos do not move, rebuild cleanly. A stale install can point at old topic names.

```bash
rm -rf build/continuum_twin install/continuum_twin
colcon build --packages-select continuum_twin
source install/setup.bash
```

## IMU bus layout

| IMU | I2C bus | Address | ROS accel topic | Fusion |
|-----|---------|---------|-----------------|--------|
| 1 | Wire1 | 0x6A | `/teensy_hub/imu_data_1` | No |
| 2 | Wire1 | 0x6B | `/teensy_hub/imu_data_2` | No |
| 3 | Wire | 0x6A | `/teensy_hub/imu_data_3` | No |
| 4 (tip) | Wire | 0x6B | `/teensy_hub/imu_data_4` | Yes |

Only IMU 4 publishes `/teensy_hub/imu_rotation_data_4`. The default visualization mode uses this topic only.

## Servo wiring

| Motor index (GUI) | Teensy pin |
|-------------------|------------|
| 1 | 1 |
| 2 | 2 |
| 3 | 3 |
| 4 | 4 |
| 5 | 5 |
| 6 | 6 |

Pulse width range is 900 to 2100 microseconds with center at 1500.
