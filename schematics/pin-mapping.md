# Pin Mapping & Hardware Notes

## ESP32-CAM Smart Tripwire Node

---

## Pin Table

| Module | Signal | ESP32-CAM Pin | Direction | Notes |
|--------|--------|---------------|-----------|-------|
| HC-SR04 | TRIG | GPIO13 | Output | 10 µs trigger pulse |
| HC-SR04 | ECHO | GPIO12 | Input | **Requires voltage divider (5 V → 3.3 V)** |
| Servo | Signal | GPIO2 | Output | PWM (LEDC channel 1, 50 Hz) |
| Power | VCC | 5 V | — | Shared rail |
| Power | GND | GND | — | Common ground |

---

## Critical Hardware Requirements

### 1. Voltage Divider on ECHO (Mandatory)

HC-SR04 Echo pin outputs 5 V. ESP32 GPIO is **not** 5 V tolerant.

```
ECHO (5 V) ─── 1 kΩ ─── GPIO12
                  │
                 2 kΩ
                  │
                 GND
```

Ratio: 2/3 → ~3.3 V at GPIO. Omitting this risks permanent damage.

### 2. Decoupling Capacitors

Place 100 µF electrolytic + 100 nF ceramic close to ESP32-CAM 5 V / GND pins. Camera and servo can cause current spikes.

### 3. Servo on GPIO2

GPIO2 used for servo. SD card support is deliberately disabled in firmware to avoid conflict.

### 4. Power Supply

Use stable 5 V source capable of supplying camera peak current plus servo stall current. Dedicated 5 V / ≥1 A supply recommended.

---

## Recommended Wiring Order

1. Common GND
2. 5 V rail + decoupling capacitors
3. Voltage divider on ECHO → GPIO12
4. TRIG → GPIO13
5. Servo signal → GPIO2

---

## Safety Checklist

- [ ] Voltage divider present on ECHO
- [ ] Decoupling capacitors installed
- [ ] Common ground connected
- [ ] Servo power and signal correctly wired
- [ ] No SD card inserted
