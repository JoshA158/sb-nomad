# Nomad: Self-Balancing SLAM Robot

A two-wheeled self-balancing robot that maps its surroundings in real time. An ESP32 runs the balance loop under FreeRTOS, and a Raspberry Pi 5 runs 2D SLAM on ROS2 Jazzy.

<!-- TODO: add a demo GIF of the robot balancing and a Foxglove map side by side -->

## Highlights

- **Jitter-free balance loop:** a FreeRTOS task decouples BNO055 IMU polling from the PID loop, so I2C clock-stretching stalls no longer inject timing jitter into the control loop.
- **Hardware-timed stepper pulses:** stepper control was rewritten from Arduino/AccelStepper to native ESP-IDF using the RMT peripheral.
- **Full 2D SLAM on a Pi 5:** rf2o laser odometry plus SLAM Toolbox on ROS2 Jazzy, visualized live in Foxglove.
- **Tilt-compensated lidar:** a custom ROS2 node corrects scans for up to ±15° of robot tilt, using data sent over a 115200-baud UART link between the Pi and ESP32.

## Results

<!-- TODO: fill in after measuring. See docs/testing.md for the measurement method. -->

### Firmware: balancing and motor control

Comparison of the three stepper backends used during development.

| Metric | AccelStepper | FastAccelStepper | ESP-IDF + RMT |
|---|---|---|---|
| Control loop rate | — | — | 100 Hz (IMU data-ready → task notification) |
| Control loop period jitter (σ / worst case) | — | — | TBD |
| Motor stall events (per 5-min bench profile) | TBD | TBD | TBD (target: 0) |
| Longest step gap while moving | TBD | TBD (~0.5–1 s observed) | TBD |
| Stall events during balancing (per 5 min) | TBD | TBD | TBD (target: 0) |
| Step-interval jitter (CV) at low / mid / high speed | TBD | TBD | TBD |
| Motion quality (video) | Choppy | Smooth, periodic stalls | Smooth, no stalls |

### Software: SLAM and mapping

Effect of the `ScanRectifier` tilt-compensation node on 2D SLAM (SLAM Toolbox + rf2o laser odometry, level maze floor).

| Metric | Without tilt compensation | With tilt compensation |
|---|---|---|
| Map dimensional error vs. measured maze (mean / max) | TBD | TBD |
| Wall thickness in map (straight walls) | TBD | TBD |
| Phantom obstacles (false occupied cells in known-free space) | TBD | TBD |
| Odometry drift (end-point error after returning to start) | TBD | TBD |
| Map quality (image) | TBD | TBD |

## System Architecture

<!-- TODO: add a block diagram at docs/media/architecture.png -->
![Architecture](docs/media/architecture.png)

The ESP32 owns everything with hard timing: IMU reads, the PID balance loop, and stepper pulse generation. The Raspberry Pi 5 handles everything that can tolerate scheduling latency: lidar, SLAM, teleoperation, and visualization. The two talk over UART at 115200 baud.

```
 BNO055 IMU --I2C--> [ ESP32 / FreeRTOS ] --RMT--> Stepper drivers --> Wheels
                          |  ^
                    UART  |  |  commands / tilt data
                          v  |
 Lidar --> [ Raspberry Pi 5 / ROS2 Jazzy ] --> rf2o --> SLAM Toolbox --> Foxglove
```

## Hardware

- **Compute:** ESP32 (balance control) and Raspberry Pi 5 (SLAM)
- **IMU:** BNO055
- **Actuators:** stepper motors driven from the ESP32's RMT peripheral <!-- TODO: motor and driver models -->
- **Lidar:** <!-- TODO: model (a YDLIDAR driver is used) -->
- **Power:** <!-- TODO: battery and regulation -->
- **Custom PCBs:** see [`hardware/`](hardware/) <!-- TODO: add schematic PDF and BOM -->

## Repository Layout

```
SB-Nomad/
├── firmware/
│   └── nomad-esp32/          # ESP-IDF project built with PlatformIO
│       ├── platformio.ini
│       ├── src/              # main.cpp, imu_test.cpp
│       └── components/       # stepper_motor_encoder (RMT)
├── software/
│   ├── dependencies.md       # third-party packages to install
│   └── ros2_ws/src/
│       ├── nomad_controller/ # teleop
│       ├── nomad_launch/     # launch files
│       ├── nomad_slam/       # SLAM and tilt compensation
│       └── nomad_vision/     # camera
├── hardware/                 # PCB files
├── mechanical/               # CAD
└── docs/
```

## Getting Started

### Prerequisites

- PlatformIO (CLI or VS Code extension) for the firmware
- Raspberry Pi 5 with ROS2 Jazzy for the software
- Third-party ROS2 packages listed in [`software/dependencies.md`](software/dependencies.md) (rf2o laser odometry, YDLIDAR driver, camera_ros), cloned into `software/ros2_ws/src/`

### Build and flash the firmware

```bash
cd firmware/nomad-esp32
pio run                 # build
pio run -t upload       # flash the ESP32
pio device monitor      # serial output
```

The BNO055 driver is a managed ESP-IDF component and is downloaded automatically from `dependencies.lock` on the first build.

### Build and run the software

```bash
cd software/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch nomad_launch <TODO: launch file name>
```

Connect Foxglove to the Pi's websocket to see the live map. <!-- TODO: port and layout file -->

## Design Decisions and Lessons Learned

**The balance loop had timing jitter.**
- *Root cause:* the BNO055 stretches the I2C clock, so a blocking read inside the control loop stalled it.
- *Fix:* IMU polling moved to its own FreeRTOS task, with data passed to the PID loop through queues and task notifications.
- *Result:* jitter went from TODO µs to TODO µs at TODO Hz.

**Stepper timing was limited by the Arduino library.**
- *Root cause:* AccelStepper generates pulses in software, which competes with other tasks under FreeRTOS.
- *Fix:* pulse generation moved to the ESP32's RMT peripheral using native ESP-IDF.
- *Result:* pulse jitter of TODO ns.

**Tilting corrupted the lidar map.**
- *Root cause:* a balancing robot is never level, so a planar scan sweeps the wrong plane.
- *Fix:* a ROS2 node uses the robot's tilt, sent from the ESP32 over UART, to correct scans for up to ±15°.
- *Result:* mapping error reduced by TODO%.

See [`docs/lessons-learned.md`](docs/lessons-learned.md) for more. <!-- TODO: write this file -->

## Roadmap

- [ ] Add measured results to the table above
- [ ] Add demo GIF and architecture diagram
- [ ] Add CI build check for the firmware
- [ ] Document the PCB in `hardware/`

## Third-Party Code

This project builds on open-source packages: rf2o laser odometry, SLAM Toolbox, the YDLIDAR ROS2 driver, camera_ros, and the BNO055 ESP-IDF component by adithya-187326. They are not vendored here. See [`software/dependencies.md`](software/dependencies.md) for sources and licenses.

## License

See [LICENSE](LICENSE).