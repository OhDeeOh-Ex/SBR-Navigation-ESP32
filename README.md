# SBR Navigation — ESP32-C3 Line-Following Module

**A modular autonomous-navigation add-on for the University of Warwick Engineering Build Space self-balancing robot.**

This project uses a six-channel infrared reflectance sensor array, an external I²C ADC and an ESP32-C3 to estimate the position of a black line and calculate proportional steering corrections. Navigation is kept separate from the robot's ESP32-S3 balancing firmware and communicates over a shared **1 Mbit/s classic CAN bus**.

> **Project status (December 2026):** Line sensing, proportional steering calculations and bidirectional CAN communication have been bench-tested. Autonomous driving and on-floor line-following are **not yet validated**.

<!-- Add an original hardware photo after uploading docs/images/navigation-hardware.jpg:
![ESP32-C3 navigation module, ADC, CAN transceiver and IR sensor array](docs/images/navigation-hardware.jpg)
-->

## Architecture

```text
Black line on floor
        |
        v
Pololu QTRX-MD-06A (6 analog reflectance channels)
        | CH0 ... CH5
        v
Adafruit ADS7830 (8-channel ADC, I2C 0x48)
        | SDA/SCL
        v
ESP32-C3 SuperMini
  - Per-channel calibration and noise filtering
  - Weighted line-position estimation
  - Proportional (P) steering calculation
        |
        v
SN65HVD230 CAN transceiver
        | CANH / CANL, 1 Mbit/s
        v
EBS-SBR ESP32-S3 main controller
  - CAN module input arbitration
  - IMU state estimation and LQR balance control
        |
        v
STM32G431 motor controllers (left and right)
```

The separation helps keep navigation experiments independent of the main robot's balancing and motor-control firmware. The ESP32-C3 is intended to provide navigation requests; the ESP32-S3 remains responsible for deciding whether to accept them and for driving the motor controllers.

## Hardware

| Part | Purpose |
| --- | --- |
| ESP32-C3 SuperMini | Navigation microcontroller |
| Pololu QTRX-MD-06A | Six-channel reflectance sensing |
| Adafruit ADS7830 | Converts the analogue IR readings over I²C |
| SN65HVD230 module | 3.3 V physical-layer CAN interface |
| EBS-SBR ESP32-S3 and STM32 motor controllers | Existing robot and balance/motor control |

### Current development wiring

| ESP32-C3 pin | Connection |
| --- | --- |
| GPIO5 | ADS7830 SDA |
| GPIO6 | ADS7830 SCL |
| GPIO4 | SN65HVD230 TXD / CTX |
| GPIO7 | SN65HVD230 RXD / CRX |
| 3V3 and GND | ADC/transceiver supply and common ground (as appropriate to module pinout) |

The sensor array's six analogue outputs connect to ADS7830 channels 0–5. The CAN transceiver's CANH and CANL connect to the existing robot bus. Check module-specific pinouts, power and bus termination before reproducing the setup. The present development hardware is being moved from temporary wiring to a secured assembly.

## Line-following algorithm

Each sensor is calibrated against white and black reference readings and normalised to a value between 0 and 1. The six channels are assigned positions:

```text
Sensor:     S1   S2   S3   S4   S5   S6
Position:   -5   -3   -1   +1   +3   +5
```

The line position is estimated using a weighted mean:

```text
error = sum(sensor_strength[i] * sensor_position[i]) / sum(sensor_strength[i])
steering = clamp(Kp * error, -1, +1)
```

The present bench-test controller uses **Kp = 0.2**. When the line is not confidently detected, the controller returns a zero steering preview and reports line loss. The final sensor calibration and control gains must be revalidated at the fixed mounting height and on each test surface.

## CAN communication

- **Bus:** classic CAN, 1 Mbit/s, shared with the main ESP32-S3 and two STM32G431 motor controllers.
- **Verified receive path:** ESP32-C3 receives messages from the live robot bus.
- **Verified transmit path:** ESP32-C3 sends five identifiable `NAVTEST` frames using temporary extended ID `0x18FF50C3`; the ESP32-S3's diagnostic log confirms reception of all five.
- **Planned navigation interface:** use the S3's existing external CAN-module interface, rather than sending commands directly to the motor controllers. The provisional navigation module ID is `0x20F` (module 15), subject to ID-allocation checks.

> **Safety:** CAN receive/transmit validation is **not** validation of autonomous steering. The final module interface must retain explicit enable/disable control, manual override, line-loss handling and command timeouts before motor-driven tests.

## Progress

| Milestone | Status |
| --- | --- |
| Simulated proportional-controller tests | Passed (11/11) |
| Live ADC and IR-array acquisition | Passed on bench |
| Sensor calibration, position estimate and P steering | Demonstrated on bench |
| C3 reception of SBR CAN traffic | Passed |
| C3 CAN test-frame transmission | Passed |
| S3 application-level reception of `NAVTEST` | Passed (5/5) |
| Live steering preview via S3 module interface | In progress |
| Secure hardware mounting and final calibration | Planned |
| Autonomous line-following floor trials | Not yet tested |

## Build and upload

The project uses **VS Code + PlatformIO** with the Arduino framework. `platformio.ini` targets `esp32-c3-devkitm-1`, the development board definition used for the ESP32-C3 SuperMini.

```bash
pio run -e navigation
pio run -e navigation -t upload
pio device monitor -b 115200
```

**Repository note:** The public `main` branch originally contained a simulation-based test harness. Before treating this README as a description of the default branch, merge/push the validated live-ADC and CAN implementation and check that the build commands still match the updated `platformio.ini`.

## Repository layout

```text
include/LineFollowing.h       Line-following result and function interface
src/LineFollowing.cpp         Weighted position and P-controller logic
src/main.cpp                  Test harness / application entry point
platformio.ini                PlatformIO environment
```

## Planned experimental evaluation

The line follower will be evaluated with a 19 mm black line on different floor surfaces, including paper, domestic wood and an industrial lab floor. Planned track shapes include a straight path, gradual curves and a sharper turn. Test results will be documented once the sensor array and electronics are securely mounted.

<!-- Optional once images/videos exist:
## Demonstration
![Mounted sensor array](docs/images/mounted-array.jpg)
![Serial output showing CAN reception](docs/images/can-test.png)
-->

## Related repositories and acknowledgement

- [EBS-SBR](https://github.com/OhDeeOh-Ex/EBS-SBR) — main self-balancing robot controller and existing external CAN-module interface.
- [BLDC-Driver](https://github.com/OhDeeOh-Ex/BLDC-Driver) — STM32 motor-controller hardware and firmware.

The navigation module was developed as an individual-project extension to the Engineering Build Space self-balancing robot at the University of Warwick. The original robot and motor-driver projects are credited to their respective maintainers; this repository focuses on the separately developed navigation subsystem.
