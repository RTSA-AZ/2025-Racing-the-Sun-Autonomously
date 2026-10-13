# RTSA

Racing the Sun - Autonomously is an ongoing development project for a solar-powered autonomous racing go-kart built for completing laps and detecting/avoiding obstacles around the [Musselman Honda Circuit](https://mhcircuit.com/). This repository contains information on the development, usage and deployment of the system in accordance with [SARSEF's](https://sarsef.org/) standards for the official [Racing the Sun](https://sarsef.org/tag/racing-the-sun/) event.

Note that some information may be independent to the system described under RTSA for usage, and should be referenced with the specific setup and components described in the repository/associated links.

## Project Layout

    2025-Racing-the-Sun-Autonomously/
        Arduino/ # Structures Related to Arduino Operation
            RTSA_integrated_REV_F/
                Controller/ # Back Motor Structures
                    ...
                    ArduinoUtils/ # Utils used by most Arduino Files
                        ...
                Steering-Control/ # Front (Steering) Motor Structures
                    ...
                UI-Management/ # UI Structures for Monitor
                    ...
                    
    docs/
        ...
        diagrams/
            ...
        mkdocs/
    RTSA/ # ROS-Related Structures (Jetson, Raspberry Pi)
        ...

## Contact

For usage, licensing and development questions related to RTSA, please contact:

