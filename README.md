# Robot Rover

<!-- Uncomment when a rover photo is available.
<p align="center">
  <img src="docs/media/rover.jpg" alt="Robot Rover" width="1000">
</p>
-->

## Table of contents

* [Project description](#project-description)
* [Hardware](#hardware)
* [Technologies](#technologies)
* [Software workflow](#software-workflow)
* [How to use it](#how-to-use-it)

## Project description

A ROS 2 mobile manipulator: a differential drive base with LiDAR navigation and an SO-101 arm. The rover is being assembled and has not been driven yet.

As of 2026-12-27, both arms are built and calibrated, and the follower mirrors the leader. Most of the wiring is done, frame design has started, and a model of the rover drives in simulation. See the [project update](docs/build-log/2026-12-27-Project-Update.md).

<!-- Add a demo GIF here. -->

## Hardware

* Raspberry Pi 5 and STM32G474 microcontroller
* Two driven wheels with encoders and a swivel caster
* RPLIDAR C1, BNO085 IMU and two USB cameras
* SO-101 follower arm, with a separate leader arm for teleoperation
* 3S LiPo with fused branches and a relay emergency stop

[Bill of materials](hardware/bom.csv) · [Mechanical design](hardware/mechanical/README.md) · [Electrical design](hardware/electrical/README.md) · [Design decisions](docs/decisions/README.md)

## Technologies

* Ubuntu 24.04 and ROS 2 Jazzy with Cyclone DDS
* `ros2_control` for the base and arm
* STM32 firmware linked to the Pi over USB CDC

## Software workflow

<!-- Add a diagram showing how sensor data and commands move through the rover. -->

[System architecture](docs/architecture/README.md) · [Software](software/README.md) · [Firmware](firmware/README.md)

## How to use it

<!-- Add setup, startup, operation and shutdown steps. -->

[Assembly checklist](docs/assembly/README.md) · [Troubleshooting](docs/troubleshooting/README.md)
