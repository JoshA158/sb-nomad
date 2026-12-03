# Nomad: Self-Balancing SLAM Robot

A two-wheeled self-balancing robot that maps its surroundings in real time. An ESP32 runs the balance loop under FreeRTOS, and a Raspberry Pi 5 runs 2D SLAM on ROS2 Jazzy.

> **Status:** Nomad v2 is fully built and working. Demo videos and measured testing results are still being documented and will be added soon. The full build write-up is on [Hackster](LINK).

<!-- TODO: add a demo GIF of the robot balancing and a Foxglove map side by side -->

## Highlights

- **Jitter-free balance loop:** IMU polling and UART communication run in their own FreeRTOS tasks pinned to core 0, while the PID loop and stepper control have core 1 to themselves. BNO055 I2C clock-stretching stalls no longer inject timing jitter into the control loop.
- **Hardware-timed stepper pulses:** stepper control was rewritten from Arduino stepper libraries (AccelStepper, then FastAccelStepper) to native ESP-IDF using the RMT peripheral.
- **Full 2D SLAM on a Pi 5:** rf2o laser odometry plus SLAM Toolbox on ROS2 Jazzy, visualized live in Foxglove.
- **Tilt-compensated lidar:** a custom ROS2 node corrects scans for up to ±15° of robot tilt, using IMU orientation sent from the ESP32 over a 115200-baud UART link.

## Results

*Measurements are in progress and will be added soon. The tables below show what will be measured.*

<!-- TODO: fill in after measuring. See docs/testing.md for the measurement method. -->

### Firmware: balancing and motor control

Comparison of the three stepper backends used during development.

| Metric | AccelStepper | FastAccelStepper | ESP-IDF + RMT |
|---|---|---|---|
| Control loop rate | — | — | 100 Hz (fixed-period IMU task → task notification) |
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

The ESP32 owns everything with hard timing: IMU reads, the PID balance loop, and stepper pulse generation. The Raspberry Pi 5 handles everything that can tolerate scheduling latency: lidar, SLAM, teleoperation, and visualization. The two talk over UART at 115200 baud: the Pi sends linear and angular velocity commands, and the ESP32 sends back the IMU orientation as a quaternion at 100 Hz.

```
 BNO055 IMU --I2C--> [ ESP32 / FreeRTOS ] --RMT--> Stepper drivers --> Wheels
                          |  ^
          IMU quaternion  |  |  velocity commands
                     UART v  |
 Lidar --> [ Raspberry Pi 5 / ROS2 Jazzy ] --> rf2o --> SLAM Toolbox --> Foxglove
```

## Hardware

- **Compute:** ESP32 (balance control) and Raspberry Pi 5 (SLAM)
- **IMU:** BNO055
- **Actuators:** 2x NEMA 17 stepper motors with A4988 drivers, stepped from the ESP32's RMT peripheral
- **Lidar:** YDLIDAR T-mini Plus
- **Camera:** Raspberry Pi Camera Module 3
- **Power:** Ovonic 4S 14.8V 1550mAh LiPo battery
- **Custom PCB:** carries the ESP32, both A4988 drivers and the BNO055. Manufactured by [PCBWay](https://www.pcbway.com). See [`hardware/`](hardware/) <!-- TODO: add schematic PDF and BOM -->

> **Build note:** the PCB was designed before the UART link to the Pi and the final power setup existed, so it has no dedicated connectors for them. On my robot, those wires are tucked into the female headers next to the ESP32's pins. If you plan to build Nomad, please open an issue first and I'll help you work out a cleaner connection.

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

Connect Foxglove to the Pi's websocket (Foxglove bridge, port 8765) to see the live map. <!-- TODO: layout file -->

## Design Decisions and Lessons Learned

**The balance loop had timing jitter.**
- *Root cause:* the BNO055 stretches the I2C clock, so a blocking read inside the control loop stalled it.
- *Fix:* IMU polling and UART communication moved to their own FreeRTOS tasks pinned to core 0, with data passed to the PID task on core 1 through task notifications and queues.
- *Result:* measurements in progress (see [Results](#results)).

**Stepper timing was limited by Arduino libraries.**
- *Root cause:* AccelStepper generates pulses in software, which made motion choppy and required run calls scattered across the main loop. FastAccelStepper fixed that using hardware timers, but introduced periodic stalls where the motors went limp for about half a second.
- *Fix:* pulse generation moved to the ESP32's RMT peripheral using native ESP-IDF, with no library in between.
- *Result:* smooth motion with no observed stalls. Measurements in progress.

**Tilting corrupted the lidar map.**
- *Root cause:* a balancing robot is never level, so a planar scan sweeps the wrong plane.
- *Fix:* a ROS2 node uses the robot's orientation, sent from the ESP32 over UART, to correct scans for up to ±15°.
- *Result:* measurements in progress (see [Results](#results)).

**A shared ground destroyed three boards.**
- *Root cause:* the ESP32 and Pi were connected over USB, tying their grounds to the motor circuit. Stepper back-EMF traveled through that shared ground and destroyed the Pi 5, the ESP32 and the BNO055.
- *Fix:* the Pi 5 got its own dedicated buck converter, and the boards no longer share a USB connection.

The full story of the build is in the [Hackster write-up](LINK).

## Roadmap

- [ ] Add measured results to the tables above
- [ ] Add demo video/GIF and architecture diagram
- [ ] Add CI build check for the firmware
- [ ] Document the PCB in `hardware/`

## Acknowledgements

Thanks to [PCBWay](https://www.pcbway.com) for sponsoring and manufacturing the custom PCB.

## Third-Party Code

This project builds on open-source packages: rf2o laser odometry, SLAM Toolbox, the YDLIDAR ROS2 driver, camera_ros, and the BNO055 ESP-IDF component by adithya-187326. They are not vendored here. See [`software/dependencies.md`](software/dependencies.md) for sources and licenses.

## License

See [LICENSE](LICENSE).
