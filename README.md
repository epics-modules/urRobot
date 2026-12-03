# Universal Robots EPICS Support Module

[![Latest Release](https://img.shields.io/github/v/tag/epics-modules/urRobot?label=release)](https://github.com/epics-modules/urRobot/releases)
[![Documentation](https://img.shields.io/badge/docs-sphinx-blue)](https://epics-modules.github.io/urRobot/)

<p align="center">
     <a href="https://epics-controls.org/">
     <img src="https://github.com/user-attachments/assets/2cbe5ed1-ba67-444c-84c9-5b67479bb15a" width="20%" />
     </a>
     &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
     <a href="https://gitlab.com/sdurobotics/ur_rtde">
     <img src="https://github.com/user-attachments/assets/6f2e1e5c-58f9-46c8-9ad3-def3766d4f1f" width="10%" />
     </a>
     <a href="https://www.universal-robots.com/">
     <img src="https://github.com/user-attachments/assets/2fdcda46-18fa-49d6-8db2-c14c2cf0f9ec" width="20%" />
     </a>
</p>

EPICS support module for controlling robotic arms from Universal Robots.

## Key Features
- Access to large number of robot commands and status information
- Control individual joints and end-effector position
- Define joint or Cartesian space waypoints with associated waypoint actions in EPICS PVs
- Define paths to move through a series of waypoints
- GUIs in MEDM, caQtDM, and CSS-Phoebus
- Supports all e-Series arms and CB-Series from CB3/CB3.1 software 3.3

## Supported Versions
- **urRobot R3-0**: use with synApps 6-3.
- **urRobot master**: waypoints and paths need lua master (newer than R3-1).
 The next lua, synApps, and urRobot releases are expected to remove this requirement.

Waypoints and paths are optional. Without them, lua is not required.

## Documentation
Full build instructions, IOC integration, usage guides, and PV reference:
**https://epics-modules.github.io/urRobot/**

## License
Copyright (c) 2026 UChicago Argonne, LLC. See [LICENSE](LICENSE) for details.
