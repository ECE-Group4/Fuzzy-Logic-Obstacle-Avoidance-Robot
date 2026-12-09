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
