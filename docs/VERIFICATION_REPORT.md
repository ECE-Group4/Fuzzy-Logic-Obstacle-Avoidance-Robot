# Verification Report: C++ / Python Parity and Hardware Validation

**Platform:** Arduino Uno R3 + Keyestudio KS0489 4WD Shield (`PCA9685 @ I2C 0x47` + Dual `TB6612FNG`) + HC-SR04 (`D12/D13`)  
**Firmware:** `firmware/keyes_robot_bluetooth_fuzzy/keyes_robot_bluetooth_fuzzy.ino` (includes `FuzzyLogicController.h`)  
**Reference Model:** `simulation/fuzzy_controller.py`  
**Verification Script:** `simulation/verify_parity.py`

---

## 1. Automated Verification Results

Running `python3 simulation/verify_parity.py` validates four invariants:

| Check | Scope | Result |
|---|---|---|
| **Header Synchronization** | `firmware/include/FuzzyLogicController.h` vs sketch copy | **PASS (byte-identical)** |
| **C++ ↔ Python Exact Parity** | 27 distances from `0.0 cm` to `200.0 cm` (`mu_N`, `mu_M`, `mu_F`, `speed%`, `PWM8`, `PCA12`, `isStopped`) | **PASS (27/27 exact match)** |
| **Mandatory Safety Cutoff** | Every integer distance `0..20 cm` yields `0.0%`, `PWM8 = 0`, `PCA12 = 0`, `isStopped = true` | **PASS** |
| **Plateau-Free Monotonicity** | Every 1 cm increment from `21 cm` to `140 cm` strictly increases defuzzified speed | **PASS (zero plateaus)** |

---

## 2. Exact C++ ↔ Python Output Matrix

| Distance (cm) | $\mu_{\text{Near}}$ | $\mu_{\text{Med}}$ | $\mu_{\text{Far}}$ | Active Rules | Speed (%) | PWM8 | PCA12 | State |
|---:|---:|---:|---:|---|---:|---:|---:|---|
| 10.0 | 0.875 | 0.000 | 0.000 | `SAFETY_STOP (d<=20cm)` | 0.0% | 0 | 0 | `SAFETY STOP & EVADE` |
| 20.0 | 0.750 | 0.000 | 0.000 | `SAFETY_STOP (d<=20cm)` | 0.0% | 0 | 0 | `SAFETY STOP & EVADE` |
| 21.0 | 0.738 | 0.017 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 30.7% | 78 | 978 | `NEAR-MED DECELERATION` |
| 25.0 | 0.688 | 0.083 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 33.2% | 85 | 1066 | `NEAR-MED DECELERATION` |
| 35.0 | 0.562 | 0.250 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 39.2% | 100 | 1254 | `NEAR-MED DECELERATION` |
| 50.0 | 0.375 | 0.500 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 47.1% | 120 | 1505 | `NEAR-MED DECELERATION` |
| 65.0 | 0.188 | 0.750 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 54.0% | 138 | 1731 | `NEAR-MED DECELERATION` |
| 80.0 | 0.000 | 1.000 | 0.000 | `R2(Med->60%)` | 60.0% | 153 | 1920 | `MEDIUM CRUISE (PEAK)` |
| 95.0 | 0.000 | 0.750 | 0.250 | `R2(Med->60%) + R3(Far->100%)` | 70.0% | 179 | 2246 | `MED-FAR TRANSITION` |
| 110.0 | 0.000 | 0.500 | 0.500 | `R2(Med->60%) + R3(Far->100%)` | 80.0% | 204 | 2560 | `MED-FAR TRANSITION` |
| 125.0 | 0.000 | 0.250 | 0.750 | `R2(Med->60%) + R3(Far->100%)` | 90.0% | 230 | 2886 | `MED-FAR TRANSITION` |
| 140.0 | 0.000 | 0.000 | 1.000 | `R3(Far->100%)` | 100.0% | 255 | 3200 | `FAST CRUISE (CLEAR)` |
| 200.0 | 0.000 | 0.000 | 1.000 | `R3(Far->100%)` | 100.0% | 255 | 3200 | `FAST CRUISE (CLEAR)` |

---

## 3. On-Hardware Verification Procedure

After flashing `firmware/keyes_robot_bluetooth_fuzzy` to the Arduino Uno R3:

1. **Verify hardware and MCU math over USB (`9600 baud`):**
   ```bash
   python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 20 --self-test
   ```
   - `'K'` confirms `PCA9685` at I2C `0x47` and live HC-SR04 echo timing on `D12/D13`.
   - `'Z'` runs the ATmega328P self-test table and verifies every distance row against `simulation/fuzzy_controller.py`.
2. **Bench demonstration (wheels lifted or `'P'` pause mode):**
   - Slowly move a flat board from `150 cm` down to `15 cm` in front of the HC-SR04 sensor.
   - Observe the live serial trace updating `MF[N, M, F]`, fired rules (`R3` → `R2+R3` → `R2` → `R1+R2` → `SAFETY_STOP`), and wheel rotation speed dropping smoothly from `100%` (`PWM8=255`) down to `30.7%` (`PWM8=78`) before halting at `20 cm`.
3. **Single-wheel direction check (wheels lifted):**
   - Send `'W'` in Serial Monitor (`9600 baud`) to spin `M1 → M2 → M3 → M4` one at a time in forward mode and confirm all four wheels push forward (`INVERT_M1_CH0 = true`, `INVERT_M2_CH2 = true`, `INVERT_M3_CH4 = false`, `INVERT_M4_CH6 = false`).
4. **Autonomous floor test (no USB cable, no Bluetooth required):**
   - Switch on the 2S 18650 battery pack and place the robot on the floor facing a flat obstacle ~1.5 m away.
   - After the 2-second hold, the robot starts autonomously, decelerates visibly across `140 cm → 21 cm`, and halts cleanly at `<= 20 cm` (or reverses and pivots right when evade mode `'E'` is enabled).

---

## 4. Live Physical Hardware Verification Log (2026-12-14, `/dev/ttyUSB0`)

Firmware compiled cleanly for `arduino:avr:uno` (**13,928 bytes / 43% flash**, **558 bytes / 27% SRAM** after removing unused Bluetooth `SoftwareSerial`), uploaded with `arduino-cli upload --verify`, and verified live via `python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 12 --self-test`:

| Hardware / MCU Check | Live Measurement | Status |
|---|---|---|
| **Serial Link** | `/dev/ttyUSB0` @ `9600 baud` (`KS0489 FUZZY ROBOT READY`) | **PASS** |
| **I²C PCA9685 Motor Shield** | Found at `0x47` + `0x70` ALLCALL (`4WD CH0–7`, `cap=3200`) | **PASS** |
| **HC-SR04 Ultrasonic Sensor** | `D12/D13` live echo `267 µs` (`4.6–4.8 cm`, `timeouts=0`) | **PASS** |
| **ATmega328P Self-Test (`'Z'`)** | `15/15` MCU rows verified against Python reference (`0` mismatches) | **PASS** |
| **Safety Cutoff (`d <= 20 cm`)** | Live `4.7 cm` obstacle held all 4 motor channels at `PWM8=0, PCA12=0` (`AUTO_STOP`) | **PASS** |
