# Hardware Wiring and Schematic Guide (Keyestudio KS0489 4WD)

This guide documents the wiring and hardware configuration of our **Keyestudio KS0489 4WD Robot Car** running the Arduino Uno R3 fuzzy logic obstacle avoidance firmware (`firmware/keyes_robot_bluetooth_fuzzy/keyes_robot_bluetooth_fuzzy.ino`).

---

## 1. Hardware Components

| Subsystem | Component | Power / Interface | Function |
|---|---|---|---|
| **Microcontroller** | Arduino Uno R3 (ATmega328P) | 5 V regulated from KS0489 shield | Runs the HC-SR04 median filter and Fuzzy Logic Controller |
| **Motor Driver Shield** | Keyestudio KS0489 4WD Shield | I2C (`A4 = SDA`, `A5 = SCL`) @ `0x47` | PCA9685 12-bit PWM controller driving dual TB6612FNG H-bridges |
| **Ultrasonic Sensor** | HC-SR04 | 5 V, `TRIG = D12`, `ECHO = D13` | Measures obstacle distance (`2–200 cm`) using 40 kHz echoes |
| **Drive Motors** | 4× 6 V TT DC Gearmotors (1:48) | PCA9685 `CH0–CH7` via 2-pin JST ports | 4WD differential skid-steer propulsion |
| **Power Pack** | 2× 18650 Li-ion cells (2S) | 7.4 V nominal / 8.4 V full charge | Powers motors directly and supplies 5 V/3 A logic via onboard LM2596S |
| **USB Serial Telemetry** | Arduino Uno USB UART (`CH340/CP2102`) | 5 V, `9600 baud` on `/dev/ttyUSB0` | Live 4 Hz fuzzy telemetry, diagnostics (`K`), self-test (`Z`), and wheel check (`W`) (Bluetooth disabled for standalone mode) |

---

## 2. Keyestudio KS0489 Pinout and I2C Motor Mapping

The KS0489 shield stacks directly onto the Arduino Uno R3 headers. Instead of consuming six digital pins for L298N control, it uses an onboard **PCA9685** I2C PWM controller at address **`0x47`** (with I2C ALLCALL `0x70`) to drive two **TB6612FNG** dual H-bridge ICs.

| Signal / Channel | Pin / PCA9685 Channel | Function |
|---|---|---|
| **I2C SDA** | Arduino `A4` | Serial data to PCA9685 (`0x47`) |
| **I2C SCL** | Arduino `A5` | Serial clock to PCA9685 (`0x47`) |
| **Motor M1 (Left Front)** | `CH0` (DIR), `CH1` (PWM) | `INVERT_M1_CH0 = true` (`CH0 = 0` Forward / `4095` Reverse); `CH1 = 0..3200` |
| **Motor M2 (Left Rear)** | `CH2` (DIR), `CH3` (PWM) | `INVERT_M2_CH2 = true` (`CH2 = 0` Forward / `4095` Reverse); `CH3 = 0..3200` |
| **Motor M3 (Right Front)** | `CH4` (DIR), `CH5` (PWM) | `INVERT_M3_CH4 = false` (`CH4 = 4095` Forward / `0` Reverse); `CH5 = 0..3200` |
| **Motor M4 (Right Rear)** | `CH6` (DIR), `CH7` (PWM) | `INVERT_M4_CH6 = false` (`CH6 = 4095` Forward / `0` Reverse); `CH7 = 0..3200` |
| **HC-SR04 TRIG** | Arduino `D12` | 10 µs ultrasonic trigger pulse |
| **HC-SR04 ECHO** | Arduino `D13` | Echo pulse width input (`pulseIn`, 30 ms timeout + stuck-HIGH recovery) |
| **USB Serial UART** | `D0 (RX)`, `D1 (TX)` | Live fuzzy telemetry and bench commands (`9600 baud`) |

> [!NOTE]
> **Motor Direction Polarity & Jumpers:** Because the Left (`M1/M2`) and Right (`M3/M4`) TT gearmotors are mounted 180° mirrored on the 4WD chassis, sending identical polarity to all 4 channels causes the robot to spin in place. The firmware sets `INVERT_M1_CH0 = true` and `INVERT_M2_CH2 = true` so all 4 wheels drive forward together. You can verify each wheel individually by sending `'W'` over Serial Monitor (`9600 baud`), or adjust direction in hardware by rotating the motor port's jumper pair 90° (horizontal ↔ vertical) on the KS0489 shield.

---

## 3. Power Distribution and Motor Protection

```text
  [2x 18650 Battery Pack (7.4V - 8.4V)]
                  |
        (Shield Power Switch)
                  |
       +----------+----------+
       |                     |
       v                     v
[Dual TB6612FNG VM]   [LM2596S 5V Buck]
  (4x TT Motors,         |
   PWM capped at         +---> Arduino Uno 5V Rail
   3200 / 4095)          +---> HC-SR04 VCC (5V)
                         +---> PCA9685 Logic (5V)
                         +---> Optional BT Header (5V)
```

1. **PWM Voltage Cap (`3200 / 4095`):** Because two freshly charged 18650 cells supply ~8.4 V to 6 V-rated TT gearmotors, `FuzzyLogicController::PCA_MAX_MOTOR_PWM` caps the 12-bit duty cycle at `3200` (~78.1%), keeping average motor voltage within safe limits.
2. **2-Second Boot Hold:** On power-up, the firmware keeps all 8 PCA9685 motor channels at `0` for 2 seconds so the battery rail stabilizes and the operator can set the robot on the floor safely before autonomous motion begins.
3. **USB Flashing Rule:** Always unplug the Bluetooth module from the shield `BT` header (`D0/D1`) before uploading new firmware over USB, because both share the ATmega328P hardware UART.

---

## 4. Direct TB6612 Fallback Wiring

If the sketch is tested on a Keyestudio shield without an I2C PCA9685 chip, `setup()` detects the absence of `0x47` and `0x40` and falls back automatically to direct digital TB6612 control:

| Side | Direction Pin | PWM Pin |
|---|---|---|
| Left Motors | `D4` (`ML_CTRL`) | `D5` (`ML_PWM`) |
| Right Motors | `D2` (`MR_CTRL`) | `D6` (`MR_PWM`) |
