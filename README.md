# ESP32 Drone Flight Controller & PID Test Stand

A personal engineering project by **Alireza Doosthosseini**: a quadcopter flight controller written from scratch for the ESP32, and a 3D-printed test stand I designed to tune its PID controller one axis at a time.

The project has two parts:

| Part | What it is | Skills |
|---|---|---|
| [**1. Drone & PID controller**](drone/) | ESP32 firmware: MPU6050 sensor fusion, complementary filter and a cascaded angle/rate PID controller, with detailed diagnostics for tuning | C/C++, Arduino, embedded systems, control theory |
| [**2. PID test stand**](test-stand/) | A single-axis rig with ball bearings that lets the drone rotate around only roll or only pitch, designed in Fusion 360 and printed without supports | 3D CAD (Fusion 360), 3D printing, mechanical design |

## How the parts work together

```mermaid
flowchart LR
    A[Test stand<br/>roll or pitch fixture] -->|drone can rotate<br/>around one axis| B[ESP32 flight controller<br/>diagnostic build]
    B -->|Serial output:<br/>angles + P/I/D terms| C[Tuning on a laptop]
    C -->|new PID gains| B
```

1. The drone is mounted on the **roll** (or **pitch**) fixture, so it can tilt around a single axis only.
2. The **diagnostic firmware** measures the angle and runs the PID controller, printing every term over Serial.
3. The gains are adjusted and tested again, safely and without risking a crash, before moving on to free flight.

## Repository structure

```
.
├── drone/
│   ├── README.md                  – flight controller documentation
│   └── firmware/drone_casting/
│       └── drone_casting.ino      – ESP32 firmware (Arduino)
└── test-stand/
    ├── README.md                  – test stand design and usage
    └── (STL files and photos to be added)
```

## Author

**Alireza Doosthosseini** – software developer (C#, ASP.NET, Swift, C/C++) with a passion for embedded systems, IoT and drones. Based in Copenhagen, Denmark.

- LinkedIn: [alireza-doosthosseini-055b572a5](https://www.linkedin.com/in/alireza-doosthosseini-055b572a5)
- GitHub: [Alireza-dh](https://github.com/Alireza-dh)
