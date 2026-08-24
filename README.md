# CUERT — Embedded Sensing Node

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-blue) ![Firmware](https://img.shields.io/badge/firmware-bare--metal%20HAL-orange) ![Team](https://img.shields.io/badge/CUERT-Embedded%20%26%20Control-brightgreen)

Firmware for the **Sensing Node** of CUERT's (Cairo University Eco-Racing Team) competition car — the STM32F103C8T6 microcontroller that reads the car's sensors and reports its state onto the vehicle's CAN bus.

---

## What Is Sensing?

**Sensing** is how the system perceives the world: sampling raw signals from physical sensors and turning them into clean, usable measurements — orientation, position, speed. It's the counterpart to **actuation**, which turns decisions back into motion. This node's job is to acquire, filter, and publish that data for the rest of the car to use.

## What Is Actuation? *(for context)*

The sibling repository, `EmbeddedActuatorNode`, is CUERT's actuation layer — it receives commands and drives the throttle DC motor, steering stepper motor, and brakes to make the car move. The data this node produces is what makes those commands safe and accurate.

## What This Node Does

| Function | How |
|---|---|
| **Orientation** | IMU (MPU6050) accelerometer + gyroscope over I2C |
| **Position** | GPS module, NMEA sentences parsed via the `lwgps` library |
| **Speed** | Quadrature wheel encoder → RPM, smoothed with a **Kalman filter** for a stable velocity estimate |
| **CAN Bus** | Publishes sensor data to the onboard Jetson Xavier, listens for its commands |

## CAN Message Map — base `0x100`

| ID | Message | Direction |
|---|---|---|
| `0x100` | IMU — X axis | Node → Jetson |
| `0x101` | IMU — Y axis | Node → Jetson |
| `0x102` | IMU — Z axis | Node → Jetson |
| `0x103` | GPS — latitude / longitude | Node → Jetson |
| `0x104` | RPM / velocity | Node → Jetson |
| `0x105` | COMMAND | Jetson → Node |

## Firmware Layout

```
Core/     main.c, API_GPS, API_IMU, RPM, kalman_filter, CAN driver
Drivers/  STM32 HAL / CMSIS
```

## Hardware

- **MCU:** STM32F103C8T6 ("Blue Pill"), bare-metal HAL, STM32CubeIDE project
- **Sensors:** MPU6050 IMU (I2C), GPS module (UART/NMEA), quadrature wheel-speed encoder

## Related Repositories

- **[EmbeddedActuatorNode](https://github.com/CUERT-dev/EmbeddedActuatorNode)** — the sibling node: receives commands and drives throttle, steering, and brakes
- **[EmbeddedSystemsDocs](https://github.com/CUERT-dev/EmbeddedSystemsDocs)** — season plan, rules, and reference documentation

## Team

CUERT (Cairo University Eco-Racing Team) — Embedded & Control sub-team.
