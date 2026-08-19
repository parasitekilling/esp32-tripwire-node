# ESP32-CAM Smart Tripwire Node

> Portable, edge-only, two-stage intrusion detection system built on the ESP32-CAM platform.

[![GitHub](https://img.shields.io/badge/GitHub-parasitekilling-181717?style=flat&logo=github)](https://github.com/parasitekilling)
[![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32-orange)](https://platformio.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

---

## Overview

A self-contained IoT security node combining ultrasonic distance sensing with visual confirmation. The system runs entirely on the edge device with zero cloud dependency.

**Detection philosophy:** Ultrasonic deviation triggers candidate detection. Camera confirms via frame difference. Both sensors must agree before alarm raises. This two-stage approach eliminates false positives from sensor noise, small movements, or transient interference.

---

## Features

| Feature | Description |
|---------|-------------|
| Distance Sensing | HC-SR04 (2–400 cm) |
| Visual Confirmation | RGB565 QVGA frame difference |
| Servo Beam Control | 0–180° via web UI (GPIO2) |
| State Machine | IDLE → CALIBRATING → ARMED |
| Evidence Storage | PSRAM ring buffer (5 JPEG pairs) |
| Web Interface | Full control at 192.168.4.1 |
| False-Positive Reduction | Mandatory dual-sensor agreement |

---

## Detection Logic

```
ARMED
  │
  ├─ Ultrasonic deviation ≤ threshold  → continue monitoring
  │
  └─ Ultrasonic deviation > threshold
       │
       ├─ Camera frame difference ≤ 4 %  → log as false positive, stay armed
       │
       └─ Camera frame difference > 4 %  → INTRUSION CONFIRMED
            ├─ Alarm flag set
            ├─ Detection counter ++
            └─ Before/After JPEG pair stored in PSRAM
```

---

## Hardware

| Component | Model | Role |
|-----------|-------|------|
| MCU | AI-Thinker ESP32-CAM | Controller + camera + PSRAM |
| Ultrasonic | HC-SR04 | Primary distance sensor |
| Servo | SG90 or equivalent | Beam angle adjustment |
| Power | Stable 5 V | Shared rail |

### Pin Mapping

| Module | Signal | ESP32-CAM Pin | Notes |
|--------|--------|---------------|-------|
| HC-SR04 | TRIG | GPIO13 | Output |
| HC-SR04 | ECHO | GPIO12 | **Must pass through voltage divider (5 V → 3.3 V)** |
| Servo | Signal | GPIO2 | PWM (SD card disabled) |
| All | VCC/GND | 5 V / GND | Common rail + decoupling capacitors |

> **Critical:** The HC-SR04 echo pin outputs 5 V. ESP32 is not 5 V tolerant. A resistor divider is mandatory. Omitting it risks permanent damage.

---

## Software Architecture

```
ESP32-CAM
├── Sensing layer (ultrasonic + camera)
├── Control layer (state machine + two-stage confirmation)
├── Storage layer (PSRAM ring buffer)
└── Interface layer (embedded web UI + HTTP server)
```

---

## Quick Start

```bash
git clone https://github.com/parasitekilling/esp32-tripwire-node.git
cd esp32-tripwire-node

pio run
pio run --target upload
pio device monitor
```

1. Power the board
2. Join Wi-Fi network `TripwireScope` (password: `12345678`)
3. Open `http://192.168.4.1`
4. Set beam angle → Calibrate → Arm

---

## Design Intent

This is an intentionally constrained, production-minded prototype:

- Minimal external dependencies
- Explicit state machine
- Conservative resource use (PSRAM only, no SD)
- Clear separation of sensing, confirmation, and presentation

The architecture favours simplicity and hardware longevity.

---

## License

MIT License. Free to use, modify, and redistribute.

---

## Built by

**parasitekilling**
- GitHub: [@parasitekilling](https://github.com/parasitekilling)
