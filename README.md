# Embedded Firmware for Autonomous Robotic Vehicles

A bare-metal firmware implementation for a four-wheel mobile robot using the Microchip dsPIC33EP512MU810. The system combines register-level peripheral configuration, multi-rate task scheduling, sensor processing, reactive motion control and serial telemetry without an operating system.

<p align="center">
  <img src="docs/buggy-platform.jpeg" width="48%" alt="Buggy hardware platform with IR sensor and RS232 interface">
</p>
<p align="center"><em>Buggy hardware platform.</em></p>

## Table of Contents

- [1. Introduction and Motivation](#1-introduction-and-motivation)
- [2. Hardware Platform](#2-hardware-platform)
- [3. System Architecture](#3-system-architecture)
- [4. Firmware Architecture](#4-firmware-architecture)
- [5. Sensor Acquisition and Signal Processing](#5-sensor-acquisition-and-signal-processing)
- [6. Vehicle Motion Control](#6-vehicle-motion-control)
- [7. Communication and Protocol Design](#7-communication-and-protocol-design)
- [8. Repository Structure and Build](#8-repository-structure-and-build)
- [9. Tools and Technologies](#9-tools-and-technologies)

## 1. Introduction and Motivation

A mobile robot must acquire sensor measurements, compute motion commands and update its actuators while handling communication and external events. The challenge is to coordinate these operations at different rates on a resource-constrained microcontroller.

This project implements a reactive controller for a ground vehicle navigating a track using a forward-facing infrared distance sensor. The firmware connects sensor acquisition to motor actuation through a periodic control loop, while a serial interface provides telemetry and runtime configuration.

## 2. Hardware Platform

The vehicle uses a 16-bit dsPIC33EP512MU810 digital signal controller, an infrared distance sensor, a battery sensing circuit and two motor-drive sides. Four PWM outputs select forward or reverse actuation on each side. The RS232 interface connects the vehicle to a host computer.

| Interface | Peripheral / pin |
|---|---|
| IR distance sensor | ADC AN14, enable RB9 |
| Battery voltage | ADC AN11 |
| Start/stop button | RE8, INT1 |
| Left reverse / forward | OC1 / OC2, RD1 / RD2 |
| Right reverse / forward | OC3 / OC4, RD3 / RD4 |
| Serial interface | UART2, RD0 TX / RD11 RX |
| Lighting | RB8, RF1, RF0, RG1, RA7 |
| Timing | Timer1 / Timer2 |

## 3. System Architecture

The main data path begins with analog sensor acquisition and ends with PWM generation. The communication subsystem provides a separate path for reporting measurements and updating navigation thresholds. Button events are handled through interrupts rather than continuous polling.

<p align="center"><img src="docs/diagrams/architecture.png" width="100%" alt="Firmware architecture and data flow"></p>

## 4. Firmware Architecture

### Code organization

The implementation is organized into functions within `main.c`, separating peripheral configuration and hardware access from application-level control. Peripheral Pin Select (PPS), GPIO direction, analog pin selection, ADC scanning, UART and Output Compare are configured directly through device registers.

| Functional layer | Representative functions |
|---|---|
| Initialization | `initDevices`, `peripheralConfig`, `adcConfig`, `uartConfig`, `pwmConfig` |
| Timing and execution | `tmr_start`, `tmr_period`, `scheduler` |
| Sensor processing | `measureDistance`, `reportBattery` |
| Vehicle control | `nextRobotState`, `updatePWMs`, `applyTorque` |
| Communication | `bufferWrite`, `bufferRead`, `sentData`, `setParameters`, `parse_byte` |

### Multi-rate task scheduling

Timer1 establishes a nominal 1 ms heartbeat. Each task maintains an elapsed-heartbeat counter and a release interval. The cooperative scheduler dispatches due tasks sequentially, allowing the control loop and slower telemetry functions to share a common timing base.

| Task | Nominal rate |
|---|---:|
| Distance acquisition and filtering | 1 kHz |
| Vehicle state and motion commands | 1 kHz |
| PWM duty-cycle update | 1 kHz |
| UART transmit service | 1 kHz |
| Command parsing | 500 Hz |
| Distance telemetry | 10 Hz |
| PWM telemetry | 10 Hz |
| Battery telemetry | 1 Hz |
| Lighting update | 1 Hz |

### Interrupt-driven events

INT1 handles the start/stop button. Timer2 provides a nominal 15 ms debounce interval before the button is checked and the vehicle state is toggled. UART reception uses an interrupt service routine to place incoming bytes into a circular buffer for subsequent processing by the scheduler.

## 5. Sensor Acquisition and Signal Processing

The ADC uses automatic sampling and sequential channel scanning to acquire the battery and infrared sensor voltages. The 10-bit conversion is scaled using a 3.3 V reference assumption.

The nonlinear response of the infrared sensor is represented by a fourth-order polynomial, where voltage is in volts and distance is in centimetres:

$$d(V)=100(2.34-4.74V+4.06V^2-1.60V^3+0.24V^4)$$

A ten-sample moving average reduces measurement fluctuations. A running sum and circular sample index allow the filter to update in constant time instead of summing the entire window at each iteration.

Battery voltage is reconstructed from the 200 kΩ / 100 kΩ resistive divider using a scaling factor of three.

## 6. Vehicle Motion Control

### Vehicle state machine

The vehicle starts in a waiting state with zero motor commands. Pressing RE8 enables motion; a second press returns the vehicle to waiting. During motion, the filtered distance selects forward motion, clockwise rotation or a proportional combination of the two.

<p align="center"><img src="docs/diagrams/state-machine.png" width="85%" alt="Vehicle state machine"></p>

### Surge and yaw commands

The controller uses two configurable distance thresholds, initially 20 cm and 80 cm. For distances between the thresholds, the normalized commands are computed as:

$$s=100\frac{d-d_{min}}{d_{max}-d_{min}},\qquad y=100-s$$

Below the lower threshold, surge is zero and yaw is 100%. Above the upper threshold, surge is 100% and yaw is zero. These are normalized actuation commands, not measured linear and angular velocities.

### Motor allocation and PWM

The commands are mapped to the left and right sides:

$$p_L=s+y,\qquad p_R=s-y$$

The allocation includes a common scaling step intended to keep both commands within the permitted duty-cycle range while preserving their ratio. The sign selects the forward or reverse output. Four Output Compare peripherals generate PWM with a configured 10 kHz carrier, independently of the nominal 1 kHz command update rate.

The motor actuation is open-loop. Vehicle lighting is updated according to the operating state and motion commands.

## 7. Communication and Protocol Design

UART2 is configured for 9600 baud. Separate 45-byte circular buffers decouple serial reception and telemetry generation from application processing. Reception is interrupt-driven, while a periodic transmit task transfers queued bytes to the UART hardware.

A byte-oriented parser identifies the start delimiter, message type, payload and end delimiter. The ASCII protocol makes telemetry readable from a serial terminal and supports runtime adjustment of navigation thresholds.

| Message | Direction | Nominal rate / purpose |
|---|---|---|
| `$MBATT,v*` | TX | 1 Hz, battery voltage |
| `$MDIST,d*` | TX | 10 Hz, distance in cm |
| `$MPWM,dc1,dc2,dc3,dc4*` | TX | 10 Hz, motor duty cycles |
| `$PCTH,min,max*` | RX | Update distance thresholds |

The buffer sizing considers the serial bandwidth and periodic telemetry load. At 9600 baud with 8N1 framing, the theoretical line capacity is 960 bytes/s. This is a design budget rather than a measured loss-free throughput guarantee.

## 8. Repository Structure and Build

```text
├── firmware/buggy-robot.X/
│   ├── main.c
│   ├── parser.h
│   ├── Makefile
│   └── nbproject/
├── docs/
│   ├── buggy-platform.jpeg
│   └── diagrams/
├── README.md
└── LICENSE
```

Open `firmware/buggy-robot.X` in MPLAB X, select the dsPIC33EP512MU810 and XC16 compiler, and regenerate local build settings for the installed toolchain. The parser implementation is included in `main.c`.

The original firmware is preserved. Timing values describe the configured nominal rates; execution-time measurements and hardware test results are not included.

## 9. Tools and Technologies

Embedded C, Microchip dsPIC33, MPLAB X IDE, XC16, register-level programming, hardware timers, interrupts, ADC, PWM, UART, circular buffers, cooperative scheduling and finite state machines.

## About the Author

**Saeed Abdollahi | Robotics Software Engineer**

My work focuses on robotics software for autonomous systems, including ROS 2, perception, state estimation, simulation, navigation, and control across wheeled and legged robotic platforms. I am particularly interested in developing modular and reproducible robotics software that can transition from simulation to real hardware.

Based in Bolzano, Italy, and open to robotics engineering opportunities across Europe.

- 📫 Email: [saeed.abdollahi.t@gmail.com](mailto:saeed.abdollahi.t@gmail.com)
- 💼 LinkedIn: [saeed-abdollahi](https://www.linkedin.com/in/saeed-abdollahi-88467b17a)

## License

Unless otherwise stated, the original content of this repository is Copyright © 2026 Saeed Abdollahi. All rights reserved.

This repository is publicly available for portfolio, research demonstration, and technical documentation purposes. Reuse, modification, redistribution, or commercial use of the original project material requires prior permission.

Third-party software, models, assets, and trademarks remain subject to their respective licenses and ownership terms.
