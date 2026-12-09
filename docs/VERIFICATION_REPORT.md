# End-to-End Verification & Live Hardware Observation Report

**Project:** Fuzzy Logic Obstacle Avoidance & Keyes Bluetooth 4WD Robot  
**Hardware Platform:** Arduino Uno R3 (CP2102) + **Keyestudio KS0489 4WD TB6612 Shield (`PCA9685 @ I2C 0x47`)** + **HC-SR04 Ultrasonic Sensor (`D12/D13`)** + **Keyes Bluetooth (`9600 baud`)**  
**Firmware Uploaded & Verified:** `firmware/keyes_robot_bluetooth_fuzzy/keyes_robot_bluetooth_fuzzy.ino` (`14,064 bytes` flash / `43%`, `1,045 bytes` SRAM / `51%`, flash-verified with `--verify` on `/dev/ttyUSB0`)

---

## 1. Root Cause Analysis & Hardware Fixes

Live I²C bus scanning and PCB hardware inspection confirmed the motor driver shield is a **Keyestudio KS0489 4WD TB6612 Motor Driver Shield** (4 white 2-pin JST motor ports, red & blue motor direction jumper caps, LM2596S buck converter, and yellow 3-pin servo block):

1. **Motor Control Architecture (`PCA9685 @ I2C 0x47`):**
   - Unlike basic L298N or direct-pin TB6612 shields (`D2/D4/D5/D6`), the KS0489 drives all 4 DC motors (`M1–M4`) over **I²C (`A4=SDA`, `A5=SCL`)** through an onboard **PCA9685 16-channel 12-bit PWM controller** at address **`0x47`** (with `0x70` ALLCALL).
   - **Fix:** Implemented a zero-dependency `<Wire.h>` PCA9685 driver that auto-probes `0x47` (fallback `0x40`) at boot, drives `M1/M2` (`CH0–3`) and `M3/M4` (`CH4–7`) with 12-bit PWM safely capped at `3200/4095` for 6V TT motors on 7.4V 2S packs, and falls back to direct TB6612 pins (`D4/D5`, `D2/D6`) if no PCA9685 is present.
2. **HC-SR04 Echo Stability (`TRIG=D12`, `ECHO=D13`):**
   - Enforced `65 ms` ping spacing (above HC-SR04's `60 ms` echo settling spec), added a 3-sample rolling median filter, and gated `SoftwareSerial` TX so interrupts never disrupt `pulseIn()`.
3. **Keyes Mobile Bluetooth (`9600 baud`):**
   - Simultaneously listens on Hardware Serial (`D0/D1`, shield `BT` header) and fallback `SoftwareSerial` (`D3 RX` with `INPUT_PULLUP` / `D11 TX`), emitting compact `<= 18-byte` 1 Hz telemetry (`D:45cm P:98 S`) for single-MTU BLE compatibility (`HM-10` / `DX-BT24`).

---

## 2. Live Hardware Observation Log (`/dev/ttyUSB0`, Real Obstacles)

### Boot & I²C Hardware Auto-Detection Capture
```text
[15:23:21.064] RX: KS0489 PCA9685+BT OK
[15:23:21.065] RX: === KS0489 HARDWARE DIAGNOSTIC ===
[15:23:21.065] RX: DRIVER: PCA9685 FOUND @ I2C 0x47 (4WD CH0-7)
[15:23:21.066] RX: I2C_DEV: 0x47
[15:23:21.066] RX: I2C_DEV: 0x70
[15:23:21.069] RX: DIST:200.0cm | MU(N:0% M:0% F:100%) | SPD:100% PWM:255 | MODE:MANUAL CMD:S
```

### Live Obstacle Introduction & Bluetooth Command Verification

| Timestamp | Event / Command Sent | Observed Live Robot Response | Status |
|---|---|---|---|
| `15:23:23–28` | Clear path observation (`10` frames) | `PCA9685 @ 0x47`, `DIST:200.0cm`, `MU(F:100%)`, `SPD:100%`, `PWM:255` | PASS |
| `15:23:28.435` | `'F'` (Forward) with obstacle at **9 cm** | `CMD:F P:0 \| BRAKE:<=20cm \| D:9cm P:0 F` (instant auto-brake) | PASS |
| `15:23:28.735` | `'S'` (Stop) | `CMD:S` | PASS |
| `15:23:29.036` | `'B'` (Backward) with obstacle close | `CMD:B P:0` (reverse allowed safely) | PASS |
| `15:23:29.336` | `'S'` (Stop) with obstacle at **16 cm** | `CMD:S \| D:16cm P:0 S` | PASS |
| `15:23:29.637` | `'L'` (Spin Left) | `CMD:L P:0` | PASS |
| `15:23:29.938` | `'R'` (Spin Right) as obstacle moves to **Medium range** | `CMD:R P:166` (65% Medium fuzzy speed) | PASS |
| `15:23:30.239` | `'G'` (Fwd-Left) as obstacle returns to **10 cm** | `CMD:G P:166 \| BRAKE:<=20cm \| D:10cm P:0 G` | PASS |
| `15:23:30.539` | `'I'` (Fwd-Right) with obstacle at **10 cm** | `CMD:I P:0` (safety brake held) | PASS |
| `15:23:30.840` | `'A'` (Autonomous Fuzzy) with obstacle at **8.7 cm** | `MODE:AUTO \| AUTO:EVADE` (Stop → Reverse → Turn) | PASS |
| `15:23:31.142` | `'T'` (Full Telemetry in Auto mode) | `DIST:8.7cm \| MU(N:85% M:0% F:0%) \| SPD:0% PWM:0 \| MODE:AUTO` | PASS |
| `15:23:31.443` | `'S'` (Emergency Stop from Auto) | `CMD:S \| D:17cm P:0 S` (exits Auto → Manual) | PASS |
| `15:23:31.744` | `'Y'` (Keyes App Avoidance Button) | `MODE:AUTO \| AUTO:EVADE` | PASS |
| `15:23:32.045` | `'M'` (Return to Manual) + `'S'` (Final Stop) | `MODE:MANUAL`, `CMD:S \| D:19cm P:0 S` | PASS |

---

## 3. Complete Obstacle Trajectory & Cross-Language Verification Matrix

### 24-Step Obstacle Introduction & Withdrawal Simulation (0–200 cm)

| Step | Distance (cm) | $\mu_{\text{Near}}$ | $\mu_{\text{Med}}$ | $\mu_{\text{Far}}$ | Speed (%) | 8-bit PWM | PCA9685 12-bit | Manual `'F'` Behavior | Autonomous `'A'` Behavior |
|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| 1 | 200.0 | 0.000 | 0.000 | 1.000 | 100.0% | 255 | 3200 | `FWD PWM=255` | `CRUISE PWM=255` |
| 2 | 180.0 | 0.000 | 0.000 | 0.667 | 100.0% | 255 | 3200 | `FWD PWM=255` | `CRUISE PWM=255` |
| 3 | 160.0 | 0.000 | 0.000 | 0.333 | 100.0% | 255 | 3200 | `FWD PWM=255` | `CRUISE PWM=255` |
| 4 | 150.0 | 0.000 | 0.167 | 0.167 | 82.5% | 210 | 2635 | `FWD PWM=210` | `CRUISE PWM=210` |
| 5 | 140.0 | 0.000 | 0.333 | 0.000 | 65.0% | 166 | 2083 | `FWD PWM=166` | `CRUISE PWM=166` |
| 6 | 120.0 | 0.000 | 0.667 | 0.000 | 65.0% | 166 | 2083 | `FWD PWM=166` | `CRUISE PWM=166` |
| 7 | 100.0 | 0.000 | 1.000 | 0.000 | 65.0% | 166 | 2083 | `FWD PWM=166` | `CRUISE PWM=166` |
| 8 | 80.0 | 0.000 | 0.667 | 0.000 | 65.0% | 166 | 2083 | `FWD PWM=166` | `CRUISE PWM=166` |
| 9 | 60.0 | 0.000 | 0.333 | 0.000 | 65.0% | 166 | 2083 | `FWD PWM=166` | `CRUISE PWM=166` |
| 10 | 50.0 | 0.167 | 0.167 | 0.000 | 47.5% | 121 | 1518 | `FWD PWM=121` | `CRUISE PWM=121` |
| 11 | 40.0 | 0.333 | 0.000 | 0.000 | 30.0% | 76 | 954 | `FWD PWM=76` | `CRUISE PWM=76` |
| 12 | 30.0 | 0.500 | 0.000 | 0.000 | 30.0% | 76 | 954 | `FWD PWM=76` | `CRUISE PWM=76` |
| 13 | 25.0 | 0.583 | 0.000 | 0.000 | 30.0% | 76 | 954 | `FWD PWM=76` | `CRUISE PWM=76` |
| 14 | 21.0 | 0.650 | 0.000 | 0.000 | 30.0% | 76 | 954 | `FWD PWM=76` | `CRUISE PWM=76` |
| 15 | 20.0 | 0.667 | 0.000 | 0.000 | 0.0% | 0 | 0 | `BRAKE:<=20cm` | `EVADE:Stop→Rev→Turn` |
| 16 | 15.0 | 0.750 | 0.000 | 0.000 | 0.0% | 0 | 0 | `BRAKE:<=20cm` | `EVADE:Stop→Rev→Turn` |
| 17 | 10.0 | 0.833 | 0.000 | 0.000 | 0.0% | 0 | 0 | `BRAKE:<=20cm` | `EVADE:Stop→Rev→Turn` |
| 18 | 5.0 | 0.917 | 0.000 | 0.000 | 0.0% | 0 | 0 | `BRAKE:<=20cm` | `EVADE:Stop→Rev→Turn` |
| 19–24 | `15→200` | Smooth recovery | — | — | `0%→100%` | `0→255` | `0→3200` | Smooth acceleration | Smooth acceleration |

### Build & Parity Verification Summary

| Subsystem | Verification Target | Result |
|---|---|---|
| **C++ ↔ Python Parity** | `firmware/include/FuzzyLogicController.h` vs `simulation/fuzzy_controller.py` | **19/19 EXACT MATCH** |
| **Plots & Simulation** | `./run_all.sh` & `make all && make demo` | **PASSED** |
| **KS0489 BT+Fuzzy Firmware** | `firmware/keyes_robot_bluetooth_fuzzy` | **COMPILED, UPLOADED & `--verify` PASSED** (`14,064 B` flash) |
| **Uno Autonomous Firmware** | `firmware/fuzzy_obstacle_avoidance_arduino_uno` | **COMPILED** (`5,922 B` flash) |
| **L298N Keyes BT Firmware** | `firmware/fuzzy_obstacle_avoidance_arduino_keyes_bt` | **COMPILED** (`6,438 B` flash) |
| **Hardware Scanner Firmware** | `firmware/robot_hardware_diagnostic_scanner` | **COMPILED** (`5,340 B` flash) |

---

## 4. Wireless Mobile Operation Checklist

1. Unplug the USB cable after flashing.
2. Plug the Keyes Bluetooth module (`HC-05` / `HC-06` / `HM-10` / `DX-BT24`) into the KS0489 `BT` header (`VCC→5V`, `GND→G`, `TXD→RX`, `RXD→TX`).
3. Insert 2x charged 18650 batteries and switch the KS0489 shield power slide switch **ON**.
4. Connect from mobile at **`9600 baud`** (PIN `1234` / `0000` for Classic BT, or BLE connect for HM-10/DX-BT24).
5. If any wheel spins backward on `'F'`, flip that channel's red/blue jumper cap on the KS0489 shield between horizontal and vertical.
