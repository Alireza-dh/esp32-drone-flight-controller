# Drone Casting – ESP32 Quadcopter Flight Controller

A quadcopter flight controller written **from scratch** for the ESP32, without ready-made flight firmware such as Betaflight or ArduPilot. The goal is to understand and own every step of the control chain: reading the IMU, sensor fusion, and a cascaded PID controller.

This folder contains the **diagnostic build**: it reads and fuses the sensor data and runs the full cascaded PID controller, but does not drive the motors. It is used on the [single-axis PID test stand](../test-stand/) to verify sensor fusion and tune the controller before flight.

## Features

- Direct register configuration of the **MPU6050** over I2C (400 kHz)
  - Digital low-pass filter enabled
  - Accelerometer range ±8 g, gyroscope range ±500 °/s
- **Start-up calibration** of gyroscope and accelerometer offsets (5,000 samples each)
- **Complementary filter** (α = 0.991) that fuses accelerometer angles with integrated gyro rates
- **Cascaded PID controller** for roll and pitch
  - Outer **angle loop**: angle error → target rotation rate
  - Inner **rate loop**: rate error → control output
- Loop time measured with `micros()` each cycle, with a safety check on `dt`
- Detailed **Serial diagnostics**: angles, target rates and every P, I and D term, for tuning

## How the controller works

```mermaid
flowchart LR
    A[MPU6050<br/>accel + gyro] --> B[Calibration<br/>offsets removed]
    B --> C[Accelerometer angles<br/>atan2]
    B --> D[Gyro rates<br/>deg/s]
    C --> E[Complementary filter<br/>alpha = 0.991]
    D --> E
    E -->|roll / pitch angle| F[Angle PID<br/>outer loop]
    F -->|target rate| G[Rate PID<br/>inner loop]
    D -->|measured rate| G
    G --> H[Control output<br/>roll / pitch]
```

1. **Sensor reading** – the 14 raw bytes (accelerometer, temperature, gyroscope) are read in one I2C burst from register `0x3B`, scaled to g and °/s, and the calibration offsets are removed.
2. **Accelerometer angles** – roll and pitch are computed with `atan2`, which is accurate at rest but noisy under vibration.
3. **Complementary filter** – the gyro rate is integrated for fast, smooth response, and a small share (0.9 %) of the accelerometer angle corrects long-term gyro drift:

   `angle = 0.991 × (angle + rate × dt) + 0.009 × accelAngle`

4. **Angle loop (outer)** – compares the desired angle with the filtered angle and produces a target rotation rate.
5. **Rate loop (inner)** – compares that target rate with the measured gyro rate and produces the final control output. The inner loop reacts quickly to disturbances, while the outer loop holds the attitude.

## Default PID gains

| Loop | Axis | P | I | D |
|---|---|---|---|---|
| Angle | Roll / Pitch | 2.0 | 0.5 | 0.007 |
| Rate | Roll / Pitch | 0.625 | 2.1 | 0.0088 |
| Rate | Yaw | 4.0 | 3.0 | 0.0 |

## Hardware

| Part | Details |
|---|---|
| Flight computer | ESP32 development board |
| IMU | MPU6050 (I2C address `0x68`) |
| Airframe | QAV250-class 5-inch quadcopter frame |
| Mechanical parts | Mounts and enclosures designed in Fusion 360 and 3D printed |

### Wiring

| MPU6050 | ESP32 |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

### Motor layout (X configuration, for the flight build)

```
   M1 (CW)      M2 (CCW)
        \        /
         \  ↑   /        ↑ = front
          [ FC ]
         /      \
        /        \
   M3 (CCW)     M4 (CW)
```

M1 front-left, M2 front-right, M3 rear-left, M4 rear-right.

## Getting started

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and add the **ESP32** board package.
2. Install the **MPU6050** library (Library Manager → search "MPU6050").
3. Open `firmware/drone_casting/drone_casting.ino`.
4. Select your ESP32 board and port, then upload.
5. Open the Serial Monitor at **115200 baud**.
6. Keep the board **flat and still** during the first seconds while the gyroscope and accelerometer are calibrated.

### Example Serial output (format; values are illustrative)

```
Roll: 0.42 | Pitch: -0.18 | Roll Target Rate: -0.85 | Pitch Target Rate: 0.37 | Roll PID: -0.61 | Pitch PID: 0.27
RateRoll: 0.0312 | RatePitch: -0.0145 | RateYaw: 0.0087
Angle Roll I: -0.0021 | Angle Pitch I: 0.0009 | Rate Roll I: -0.0037 | Rate Pitch I: 0.0016
Roll P/I/D: -0.5506 / -0.0037 / -0.0563
Pitch P/I/D: 0.2403 / 0.0016 / 0.0251
--------------------------------
```

## Roadmap

- [x] MPU6050 register configuration and calibration
- [x] Complementary filter for roll and pitch
- [x] Cascaded angle + rate PID with full diagnostics
- [ ] X-quad motor mixer and PWM output to the ESCs
- [ ] Yaw rate loop
- [ ] Integral anti-windup and output limits
- [ ] ESP32 Wi-Fi web interface for live PID tuning, arming and calibration
- [ ] iOS control app (Swift) integration
- [ ] Single-axis tuning results on the [PID test stand](../test-stand/)

## Author

**Alireza Doosthosseini** – software developer (C#, ASP.NET, Swift, C/C++) with a passion for embedded systems, IoT and drones.

- LinkedIn: [alireza-doosthosseini-055b572a5](https://www.linkedin.com/in/alireza-doosthosseini-055b572a5)
- GitHub: [Alireza-dh](https://github.com/Alireza-dh)
