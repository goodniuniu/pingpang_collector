# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is the `pingpang_collector` repository for building an automatic table tennis ball collector device. The project combines software development, 3D printing, and mechanical engineering to create a robot that can automatically collect ping pong balls.

## Project Goals

- Design and build an autonomous robot that can collect table tennis balls
- Use 3D printing for custom mechanical parts
- Implement computer vision for ball detection
- Create navigation and control algorithms
- Integrate hardware components (motors, sensors, controllers)

## System Architecture

The project consists of:
- **Mechanical System**: 3D printed chassis, ball collection mechanism, wheel system
- **Electronic System**: Microcontroller, motors, sensors (camera, ultrasonic), power management
- **Software System**: Computer vision, navigation algorithms, motor control, user interface

## Development Setup

### Software Stack
- **Programming Language**: Python (for computer vision and high-level control)
- **Microcontroller**: Arduino/C++ (for low-level motor/sensor control)
- **Computer Vision**: OpenCV, Raspberry Pi Camera
- **CAD Software**: Fusion 360 or similar for 3D modeling
- **3D Printing**: Cura or similar slicer software

### Hardware Requirements
- Raspberry Pi (main processing)
- Arduino (motor control)
- Camera module (ball detection)
- DC motors with encoders
- Ultrasonic sensors (obstacle avoidance)
- 3D printer for custom parts
- Battery power system

## Project Structure

```
pingpang_collector/
├── software/          # Control software and algorithms
│   ├── computer_vision/    # Ball detection code
│   ├── navigation/         # Movement planning
│   └── motor_control/      # Hardware interface
├── hardware/          # Hardware specifications and wiring
├── cad/              # 3D models for printing
└── docs/             # Documentation and designs
```

## Development Commands

This section will be updated as the project develops with specific build and test commands.