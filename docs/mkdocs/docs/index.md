# RTSA

Racing the Sun - Autonomously is an ongoing development project for a solar-powered autonomous racing go-kart built for completing laps and detecting/avoiding obstacles around the [Musselman Honda Circuit](https://mhcircuit.com/). This repository contains information on the development, usage and deployment of the system in accordance with [SARSEF's](https://sarsef.org/) standards for the official [Racing the Sun](https://sarsef.org/tag/racing-the-sun/) event.

Note that some information may be independent to the system described under RTSA for usage, and should be referenced with the specific setup and components described in the repository/associated links.

## Project Layout

    
    2025-Racing-the-Sun-Autonomously/
    ├── Arduino/                     # Embedded Firmware
    │   ├── MainController/          # Drive, Braking, and Operating modes
    │   ├── SteerController/         # Front-wheel Feedback/Steering Motor Control
    │   ├── shared_libs/include/     # Shared Controller Constants/Utilities
    │   └── Arduino_Non_Impl/        # Earlier Sketches and UI Reference Code
    ├── RTSA2/                      # ROS 2 Autonomy Software
    │   ├── src/yolop_ros2/         # Camera, LiDAR obstacle, and YOLOP nodes
    │   └── start_kart_headless.sh  # Headless ROS 2 Startup Script
    ├── docs/
    │   └── mkdocs/                 # Site Configuration and Documentation Pages
    └── artifact_archive/
        └── RTSA-1-2025/            # Previous Team's ROS Workspace/Setup Notes
   
## Getting Started

If this is your first time using the RTSA-2 stack, please refer to [Repository Setup](./Repository%20Setup.md) for information on cloning and working within the repository.

## Contact

For usage, licensing and development questions related to RTSA, please contact:

