# ROS 2 Autonomous Indoor Mapping and Navigation Robot

**Master's Graduate Project | Computer Engineering | California State University, Fullerton | Fall 2026**

An autonomous differential-drive mobile robot that explores unknown indoor environments, generates occupancy-grid maps, localizes itself on saved maps, and navigates to user-selected destinations through a browser-based control interface.

The project integrates ROS 2 Jazzy on a Raspberry Pi 4 with an STM32F446RE for real-time motor control. A custom exploration algorithm extends the mapping workflow with close-range boundary verification, while a web dashboard enables headless operation without requiring RViz.

<p align="center">
  <img src="media/photos/1.jpeg" width="43%" alt="Top view of the robot"> <img src="media/photos/2.jpeg" width="43%" alt="Front view of the robot">
</p>
<p align="center"><em>Physical robot prototype: top and front views.</em></p>

[Robot photographs](media/photos/) | [Dashboard screenshots](media/screenshots/) | [Demonstration video (MP4)](media/videos/1.mp4)

## Key Features

- Autonomous mapping using SLAM Toolbox and custom frontier-based exploration.
- Close-range boundary verification and motion-based scan processing.
- Saved-map localization using AMCL and autonomous navigation using Nav2.
- Dynamic obstacle avoidance, software collision monitoring, and recovery behaviors.
- STM32-based closed-loop motor speed control and calibrated differential-drive odometry.
- Demonstrated navigation through a 40 cm passage in two experimental trials.
- Password-protected HTTPS dashboard with joystick and keyboard control.
- Live map, robot pose, LiDAR scan and planned-path visualization.
- Map saving and loading, and manual assistance during autonomous mapping.
- Automatic dashboard startup through systemd, with headless operation and idle startup.

## Experimental Highlights

| Metric | Observed result |
| --- | --- |
| Odometry distance error before calibration | 4.33% |
| Odometry distance error after calibration | 0.18% |
| Narrowest successfully tested passage | 40 cm |
| Successful 40 cm passage trials | 2 |
| Mean completion time for the two 40 cm trials | 37.58 s |
| SLAM map resolution | 5 cm |
| Saved-map navigation local costmap resolution | 2.5 cm |

These results describe the reported experimental trials, not a general accuracy or safety guarantee.

## Contents

- [Hardware specifications](#hardware-specifications)
- [System architecture](#system-architecture)
- [STM32 firmware](#stm32-firmware)
- [ROS 2 mapping and navigation](#ros-2-mapping-and-navigation)
- [Autonomous exploration](#autonomous-exploration)
- [Web-based control interface](#web-based-control-interface)
- [Experimental results](#experimental-results)
- [Repository structure](#repository-structure)
- [Getting started](#getting-started)
- [Safety and limitations](#safety-and-limitations)
- [Future improvements](#future-improvements)
- [Author](#author)

## Hardware Specifications

| Component | Specification |
| --- | --- |
| Main computer | Raspberry Pi 4 Model B, 8 GB RAM |
| Microcontroller | STMicroelectronics NUCLEO-F446RE |
| Motor driver | Cytron MDD10A, dual channel, 10 A per channel |
| Motors | Two 12 V, nominal 300 RPM DC metal gearmotors with encoders |
| LiDAR | SLAMTEC RPLIDAR A1M8, 360-degree scanning |
| Battery | 3S LiPo, 11.1 V, 5200 mAh, 80C |
| Voltage converter | DC-DC buck converter, rated 5 V / 5 A USB-C output |
| Drivetrain | Differential drive with passive caster |

**Software and technologies:** ROS 2 Jazzy, Python, Embedded C, STM32CubeIDE, STM32 HAL, SLAM Toolbox, Nav2, AMCL, URDF, TF2, HTML, CSS, JavaScript, HTTPS, JSON, Linux, systemd and Git.

## System Architecture

The Raspberry Pi performs high-level perception, mapping, localization, planning and dashboard operations. The STM32 handles low-level motor control and encoder feedback.

```mermaid
flowchart TD
    UI[Web dashboard] <-->|HTTPS| PI[Raspberry Pi 4 - ROS 2 Jazzy]
    LIDAR[RPLIDAR A1M8] --> SCAN[LiDAR driver]
    SCAN --> SLAM[SLAM Toolbox]
    SCAN --> AMCL[AMCL]
    SCAN --> NAV[Nav2]
    SLAM --> EXP[Custom Explorer]
    EXP -->|Navigation goals| NAV
    SLAM --> NAV
    AMCL --> NAV
    PI --- SLAM
    PI --- AMCL
    PI --- EXP
    PI --- NAV
    NAV --> BRIDGE[Motor bridge]
    PI -->|Manual commands| BRIDGE
    BRIDGE <-->|USB serial| STM[STM32F446RE]
    STM -->|PWM and direction| DRIVER[Cytron MDD10A]
    DRIVER --> MOTORS[DC gearmotors]
    MOTORS -->|Encoder feedback| STM
```

*Simplified functional architecture. Mapping and saved-map localization operate in separate modes; command arbitration and collision-monitoring stages are omitted from this diagram for readability.*

## STM32 Firmware

The STM32 handles time-sensitive motor control independently of the Raspberry Pi.

- Hardware timer-based PWM generation and quadrature encoder processing.
- Real-time RPM calculation and PI speed control with feedforward.
- Integral anti-windup and motor direction control.
- UART communication at 115200 baud.
- Communication watchdog and configured maximum wheel-speed limitation.

The repository includes the STM32CubeIDE project, HAL drivers, CMSIS, linker scripts and configuration files.

[Open firmware project](firmware/Robot_Motor_Control/) | [Main firmware source](firmware/Robot_Motor_Control/Core/Src/main.c)

## ROS 2 Mapping and Navigation

Separate configurations are used for autonomous mapping and saved-map navigation.

| Component | Mapping mode | Saved-map navigation mode |
| --- | --- | --- |
| Mapping / localization | SLAM Toolbox | AMCL with saved map |
| Goal source | Custom Explorer | User-selected destination |
| Global planner | NavFn | SmacPlanner2D |
| Local controller | Regulated Pure Pursuit | DWB |
| Map resolution | 0.05 m | Saved occupancy grid |
| Navigation local costmap | Mode-specific configuration | 0.025 m |

Saved-map navigation incorporates global and local costmaps, behavior-tree recovery mechanisms and a Collision Monitor.

## Autonomous Exploration

The exploration and mapping workflow combines three techniques:

1. **Frontier-based exploration:** Detects boundaries between known free space and unexplored regions, evaluates reachable candidates using breadth-first search, and selects navigation goals based on travel distance and clearance.
2. **Close-range boundary verification:** Encourages the robot to inspect boundaries that may have been observed only from a distance.
3. **Motion-based LiDAR scan processing:** Uses movement and timing thresholds for SLAM scan processing to reduce redundant updates without requiring the robot to reduce its driving speed solely for scan acquisition.

The Explorer requests navigation goals through Nav2 rather than directly controlling wheel speeds.

## Web-Based Control Interface

The browser-based dashboard provides four operating modes.

| Mode | Function |
| --- | --- |
| Idle | System standby and monitoring |
| Manual | Joystick and keyboard driving |
| Mapping | Autonomous exploration and map generation |
| Navigation | Saved-map localization and autonomous goal navigation |

### System Dashboard

<p align="center">
  <img src="media/screenshots/2.jpeg" width="95%" alt="Robot dashboard showing system status and resource usage">
</p>

### Autonomous Mapping

<p align="center">
  <img src="media/screenshots/5.jpeg" width="95%" alt="Autonomous mapping interface with live occupancy-grid map">
</p>

[View all dashboard screenshots](media/screenshots/)

## Experimental Results

### Odometry Calibration

| Parameter | Before calibration | After calibration |
| --- | ---: | ---: |
| Effective wheel radius | 32.5 mm | 34.09 mm |
| Actual distance | 281 cm | 282 cm |
| Estimated distance | 268.83 cm | 281.48 cm |
| Absolute percentage distance error | 4.33% | 0.18% |

The effective wheel radius was adjusted to improve distance estimation. These measurements are from individual calibration trials; they do not establish accuracy across all surfaces, speeds or trajectories.

### Narrow-Passage Testing

| Passage width | Result | Completion time |
| --- | --- | ---: |
| 50 cm | Passed | 32.44 s |
| 40 cm (Trial 1) | Passed | 32.38 s |
| 40 cm (Trial 2) | Passed | 42.77 s |

**Average completion time for the two 40 cm trials: 37.58 seconds.**

### Key Configuration Parameters

| Parameter | Value |
| --- | ---: |
| Effective wheel radius | 34.09 mm |
| Effective wheel separation | 239.1 mm |
| Effective encoder counts | 490 counts/revolution |
| Maximum configured wheel speed | 200 RPM |
| Maximum configured navigation linear speed | 0.714 m/s |
| SLAM map resolution | 0.05 m |
| Saved-map navigation local costmap resolution | 0.025 m |

## Repository Structure

Selected directories and files:

```text
ros2-autonomous-mapping-robot/
|-- src/                         # ROS 2 packages
|-- web_control/                 # Web dashboard and backend
|-- firmware/
|   `-- Robot_Motor_Control/      # STM32CubeIDE project
|       |-- Core/                # Firmware source and headers
|       |-- Drivers/             # STM32 HAL and CMSIS
|       `-- Robot_Motor_Control.ioc
|-- media/
|   |-- photos/
|   |-- screenshots/
|   `-- videos/
`-- README.md
```

## Getting Started

### 1. Clone the repository

```bash
git clone https://github.com/rushabh2405/ros2-autonomous-mapping-robot.git
cd ros2-autonomous-mapping-robot
```

### 2. Build the ROS 2 workspace

Install ROS 2 Jazzy and the required project dependencies, including Nav2, SLAM Toolbox and the RPLIDAR driver. With the appropriate dependencies installed, build the workspace on the ROS 2 host:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 3. Program the STM32

1. Open STM32CubeIDE.
2. Import the project from `firmware/Robot_Motor_Control/`.
3. Build the firmware.
4. Connect the NUCLEO-F446RE board.
5. Program the microcontroller.

These are overview instructions, not a complete deployment procedure. Hardware-specific serial ports, ROS 2 dependencies, service configuration, authentication credentials and network settings must be configured locally before operating the robot.

## Safety and Limitations

- Designed for supervised indoor operation on suitable surfaces.
- Wheel slip can introduce odometry errors.
- Two-dimensional LiDAR cannot detect every obstacle.
- Exploration completion does not guarantee complete environmental coverage.
- Software collision monitoring does not replace a physical emergency power cutoff.
- Manual operation requires particular care because obstacle protection depends on the active mode.

## Future Improvements

- Improve drivetrain and mechanical stability.
- Integrate an IMU and sensor fusion using an extended Kalman filter (EKF).
- Evaluate higher-resolution mapping on more powerful onboard computing hardware.
- Improve battery management and monitoring.

## Author

**Rushabh Pankaj Chauhan**  
Master of Science in Computer Engineering  
California State University, Fullerton  
Department of Electrical and Computer Engineering

**Course:** EGEC 597 - Graduate Project  
**Semester:** Fall 2026  
**Project Advisor:** Dr. Rakeshkumar V. Mahto
