# maze-solving-robot
Arduino Mega-based maze-solving robot using NEMA 17 stepper motors, ultrasonic sensors, wall-following and TCS3200 colour detection.

# Maze Solving and Wall Following Robot

## Project Overview

This project focuses on developing an autonomous maze-solving robot using an Arduino Mega 2560. The robot navigates through a maze using ultrasonic sensors, follows walls using the left-hand rule, and detects specific floor colours using a TCS3200 colour sensor.

## Features

- Autonomous maze navigation.
- Left-hand rule maze-solving algorithm.
- Left-wall following.
- Three HC-SR04 ultrasonic sensors for obstacle detection.
- TCS3200 colour detection.
- Automatic 90°, 180° and 720° rotations.
- Two NEMA 17 stepper motors controlled by A4988 drivers.

## Hardware Components

| Component | Quantity |
|---|---:|
| Arduino Mega 2560 | 1 |
| NEMA 17 Stepper Motors | 2 |
| A4988 Drivers | 2 |
| HC-SR04 Ultrasonic Sensors | 3 |
| TCS3200 Colour Sensor | 1 |
| Wheels | 2 |
| Robot Chassis | 1 |
| Battery and Power Supply | As required |

## Pin Configuration

### Stepper Motors

| Connection | Arduino Pin |
|---|---:|
| Left STEP | 2 |
| Left DIR | 3 |
| Right STEP | 4 |
| Right DIR | 5 |

### Ultrasonic Sensors

| Sensor | TRIG | ECHO |
|---|---:|---:|
| Front | 10 | 9 |
| Left | 51 | 50 |
| Right | 49 | 48 |

### TCS3200 Colour Sensor

| Sensor Pin | Arduino Pin |
|---|---:|
| S0 | 22 |
| S1 | 23 |
| S2 | 24 |
| S3 | 25 |
| OUT | 26 |

## Navigation Algorithm

The robot uses the left-hand rule:

1. Turn left if the left path is open.
2. Move forward if the left path is blocked and the front is open.
3. Turn right if the left and front paths are blocked and the right is open.
4. Turn 180° if all paths are blocked.

## Colour Detection

The TCS3200 sensor is mounted underneath the robot to detect a selected colour on the maze floor. When the target colour is confirmed, the robot stops and performs a 720° rotation before finishing its operation.

## Mechanical Specifications

- Wheel diameter: 6.5 cm
- Wheel track: 12.5 cm
- Stepper motor step angle: 1.8°
- Microstepping: 1/16

## Software and Tools

- Arduino IDE
- Arduino Mega 2560
- AccelStepper Library
- SolidWorks (mechanical design)

## Project Status

Development in progress.

## Author

Jayasinghe K J A C
