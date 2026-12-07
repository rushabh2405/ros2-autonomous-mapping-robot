

\# ROS 2 Autonomous Indoor Mapping and Navigation Robot



\## Project Overview



An autonomous differential-drive mobile robot capable of exploring unknown indoor environments, generating maps, localizing itself, avoiding obstacles, and navigating to user-selected destinations through a web-based control interface.



Developed as a Master's graduate project in Computer Engineering at California State University, Fullerton.



\## Project Gallery



<p align="center">

&#x20; <img src="media/photos/1.jpeg" width="45%">

&#x20; <img src="media/photos/2.jpeg" width="45%">

</p>



\[View All Robot Photographs](media/photos/)



\[View Dashboard Screenshots](media/screenshots/)



\[Watch Robot Demonstration Video](media/videos/1.mp4)



\## Key Features



\- Autonomous indoor mapping using SLAM Toolbox

\- Custom frontier-based autonomous exploration

\- Close-range boundary verification

\- Motion-based LiDAR scan processing

\- Saved-map navigation using Nav2

\- Adaptive Monte Carlo Localization (AMCL)

\- Dynamic obstacle avoidance and collision monitoring

\- STM32-based closed-loop motor speed control

\- Calibrated differential-drive odometry

\- Narrow-passage navigation

\- Password-protected HTTPS web dashboard

\- Manual driving using joystick and keyboard

\- Real-time map, robot position, LiDAR and path visualization

\- Map saving and loading

\- Manual assistance during autonomous mapping

\- Automatic dashboard startup using systemd

\- Headless operation without requiring RViz



\## Hardware Specifications



| Component | Specification |

|---|---|

| Main Computer | Raspberry Pi 4 Model B, 8 GB RAM |

| Microcontroller | STMicroelectronics NUCLEO-F446RE |

| Motor Driver | Cytron MDD10A Dual Channel 10A |

| Motors | Two 12V 300 RPM DC Metal Gearmotors with Encoders |

| LiDAR | SLAMTEC RPLIDAR A1M8, 360-degree scanning |

| Battery | 3S LiPo, 11.1V, 5200mAh, 80C |

| Voltage Converter | DC-DC Buck Converter, 5V 5A USB-C Output |

| Drivetrain | Differential Drive with Passive Caster |



\## Software and Technologies



\- ROS 2 Jazzy

\- Python

\- Embedded C

\- STM32CubeIDE

\- STM32 HAL

\- SLAM Toolbox

\- Navigation2 (Nav2)

\- AMCL

\- URDF and TF2

\- HTML, CSS and JavaScript

\- HTTPS and JSON

\- Linux and systemd

\- Git and GitHub



\## System Architecture



The system is divided into high-level processing and low-level embedded control.



```text

Web Dashboard

&#x20;     |

Raspberry Pi 4B

&#x20;     |

ROS 2 Jazzy

&#x20;     |

&#x20;     +-- LiDAR Driver

&#x20;     +-- SLAM Toolbox

&#x20;     +-- Custom Explorer

&#x20;     +-- AMCL

&#x20;     +-- Nav2

&#x20;     +-- Motor Bridge

&#x20;             |

&#x20;        USB Serial

&#x20;             |

&#x20;        STM32F446RE

&#x20;             |

&#x20;        PI + Feedforward Control

&#x20;             |

&#x20;        Cytron MDD10A

&#x20;             |

&#x20;         DC Motors

&#x20;             |

&#x20;        Encoder Feedback

```



\## STM32 Firmware



The STM32 handles time-sensitive motor control independently of the Raspberry Pi.



Implemented features:



\- Hardware timer-based PWM generation

\- Quadrature encoder processing

\- Real-time RPM calculation

\- PI control with feedforward

\- Integral anti-windup

\- Motor direction control

\- UART communication at 115200 baud

\- Communication timeout protection

\- Maximum wheel-speed limitation



The complete STM32CubeIDE project, including HAL drivers, CMSIS, linker scripts and configuration files, is available in:



\[STM32 Firmware](firmware/Robot\_Motor\_Control/)



\[Main Firmware Source Code](firmware/Robot\_Motor\_Control/Core/Src/main.c)



\## Autonomous Exploration



The custom exploration algorithm combines three techniques:



1\. Frontier-Based Exploration

2\. Close-Range Boundary Verification

3\. Motion-Based LiDAR Scan Processing



The Explorer identifies unexplored boundaries, evaluates reachable destinations using breadth-first search, and selects navigation goals based on travel distance, obstacle clearance and exploration priority.



Close-range boundary verification encourages the robot to inspect environmental boundaries that may have been observed only from a distance.



\## Mapping and Navigation



\### Mapping Mode



\- SLAM Toolbox

\- 5 cm occupancy-grid resolution

\- NavFn global planner

\- Regulated Pure Pursuit controller

\- Custom autonomous Explorer



\### Saved-Map Navigation Mode



\- AMCL localization

\- SmacPlanner2D global planner

\- DWB local controller

\- Global and local costmaps

\- 2.5 cm local costmap resolution

\- Behavior-tree recovery mechanisms

\- Collision Monitor



Separate configurations were developed to optimize mapping and saved-map navigation independently.



\## Web-Based Control Interface



The browser-based dashboard provides four operating modes:



| Mode | Function |

|---|---|

| Idle | System standby and monitoring |

| Manual | Joystick and keyboard driving |

| Mapping | Autonomous exploration and map generation |

| Navigation | Localization and autonomous goal navigation |



<p align="center">

&#x20; <img src="media/screenshots/2.jpeg" width="90%">

</p>



<p align="center">

&#x20; <img src="media/screenshots/5.jpeg" width="90%">

</p>



\[View All Dashboard Screenshots](media/screenshots/)



\## Experimental Results



\### Odometry Calibration



| Parameter | Before Calibration | After Calibration |

|---|---:|---:|

| Effective Wheel Radius | 32.5 mm | 34.09 mm |

| Actual Distance | 281 cm | 282 cm |

| Estimated Distance | 268.83 cm | 281.48 cm |

| Distance Error | 4.33% | 0.18% |



These results represent individual calibration trials rather than a general accuracy guarantee.



\### Narrow-Passage Testing



| Passage Width | Result | Completion Time |

|---|---|---:|

| 50 cm | Passed | 32.44 s |

| 40 cm - Trial 1 | Passed | 32.38 s |

| 40 cm - Trial 2 | Passed | 42.77 s |



Average completion time for the two 40 cm trials: 37.58 seconds.



\### Key Configuration Parameters



| Parameter | Value |

|---|---:|

| Effective Wheel Radius | 34.09 mm |

| Effective Wheel Separation | 239.1 mm |

| Effective Encoder Counts | 490 counts/revolution |

| Maximum Configured Wheel Speed | 200 RPM |

| Maximum Configured Linear Speed | 0.714 m/s |

| SLAM Map Resolution | 5 cm |

| Navigation Local Costmap Resolution | 2.5 cm |



\## Repository Structure



```text

ros2-autonomous-mapping-robot/

├── src/                  # ROS 2 packages

├── web\_control/          # Web dashboard and backend

├── firmware/

│   └── Robot\_Motor\_Control/

│       ├── Core/

│       ├── Drivers/

│       └── Robot\_Motor\_Control.ioc

├── media/

│   ├── photos/

│   ├── screenshots/

│   └── videos/

└── README.md

```



\## Getting Started



Clone the repository:



```bash

git clone https://github.com/rushabh2405/ros2-autonomous-mapping-robot.git

cd ros2-autonomous-mapping-robot

```



\### ROS 2 Software



Install ROS 2 Jazzy and the required project dependencies, including Nav2, SLAM Toolbox and the RPLIDAR driver.



Build the ROS 2 workspace:



```bash

source /opt/ros/jazzy/setup.bash

colcon build --symlink-install

source install/setup.bash

```



\### STM32 Firmware



1\. Open STM32CubeIDE.

2\. Import the project from firmware/Robot\_Motor\_Control.

3\. Build the firmware.

4\. Connect the NUCLEO-F446RE board.

5\. Program the microcontroller.



Hardware-specific serial ports, authentication credentials and network settings must be configured locally before operation.



\## Safety and Limitations



\- Designed for supervised indoor operation.

\- Wheel slip can introduce odometry errors.

\- Two-dimensional LiDAR cannot detect every obstacle.

\- Exploration completion does not guarantee complete environmental coverage.

\- Software collision monitoring does not replace a physical emergency power cutoff.



\## Future Improvements



\- Improved drivetrain and mechanical stability

\- IMU integration and sensor fusion using EKF

\- Higher-performance onboard computing

\- Higher-resolution mapping

\- Improved battery management and monitoring



\## Author



\*\*Rushabh Pankaj Chauhan\*\*



Master of Science in Computer Engineering



California State University, Fullerton



Department of Electrical and Computer Engineering



\*\*Course:\*\* EGEC 597 - Graduate Project



\*\*Semester:\*\* Fall 2026



\*\*Project Advisor:\*\* Dr. Rakeshkumar V. Mahto



