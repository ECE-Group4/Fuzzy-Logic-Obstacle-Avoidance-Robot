# Fuzzy Logic Obstacle Avoidance & Keyes Bluetooth 4WD Robot

A complete, hardware-verified mobile robotics project implementing a **Mamdani-style Triangular Fuzzy Logic Controller (FLC)** for smooth obstacle avoidance, continuous PWM speed regulation, and wireless **Keyes Bluetooth** mobile control on an **Arduino Uno R3** with the **Keyestudio KS0489 4WD TB6612 Motor Driver Shield (`PCA9685 @ I2C 0x47`)** and **HC-SR04** ultrasonic sensor.

Unlike crisp bang-bang control (*"if distance < 20 cm, stop; else 100% speed"*), fuzzy control continuously maps ultrasonic distance readings into smooth acceleration, proportional deceleration, mandatory collision auto-braking (`<= 20 cm`), and 4-stage autonomous evasion.

---

## Table of Contents
1. [Key Features](#1-key-features)
2. [Repository Structure](#2-repository-structure)
3. [Hardware Architecture & Pinout Tables](#3-hardware-architecture--pinout-tables)
4. [Fuzzy Logic Controller Mathematical Design](#4-fuzzy-logic-controller-mathematical-design)
5. [System Diagrams & Control Curves](#5-system-diagrams--control-curves)
6. [Keyes Mobile Bluetooth Control Protocol](#6-keyes-mobile-bluetooth-control-protocol)
7. [Quickstart: Simulation, Parity & Firmware Upload](#7-quickstart-simulation-parity--firmware-upload)
8. [Live Hardware & Simulation Verification Results](#8-live-hardware--simulation-verification-results)
9. [Troubleshooting Guide](#9-troubleshooting-guide)
10. [Documentation & Issue Tracker](#10-documentation--issue-tracker)

---

## 1. Key Features

- **Zero-Dependency KS0489 `PCA9685` I²C Motor Driver (`0x47`):** Auto-detects the Keyestudio KS0489 onboard `PCA9685` 12-bit PWM controller at I²C address `0x47` (fallback `0x40`) using `<Wire.h>` only, driving all 4 DC motors (`M1–M4` on `CH0–CH7`) with safe `3200/4095` PWM capping for 6V TT motors on 2S Li-ion packs, and seamlessly falls back to direct TB6612 pins (`D4/D5`, `D2/D6`) on non-PCA9685 shields.
- **Smooth Triangular Fuzzy Speed Control:** Continuous weighted-average defuzzification across `Near`, `Medium`, and `Far` fuzzy sets with zero speed discontinuities.
- **Noise-Immune HC-SR04 Sensing (`D12/D13`):** `65 ms` ping spacing (above HC-SR04's `60 ms` echo settling specification) combined with a 3-sample rolling median filter to eliminate single-ping spikes.
- **Dual Manual + Autonomous Keyes Bluetooth Control (`9600 baud`):** Listens simultaneously on Hardware Serial (`D0/D1`, shield `BT` header) and fallback `SoftwareSerial` (`D3 RX` with `INPUT_PULLUP` / `D11 TX`), emitting compact `<= 18-byte` BLE-MTU-safe telemetry.
- **Active Collision Protection:** Mandatory `<= 20 cm` auto-brake in manual forward modes (`BRAKE:<=20cm`) and gear-safe 4-stage autonomous evasion (`Cruise → 120 ms Stop → 300 ms Reverse → 350 ms Spin Right`).
- **End-to-End Verified:** **19/19 exact C++↔Python mathematical parity**, all 4 Arduino sketches compile cleanly, and physical hardware (`PCA9685 @ 0x47`, HC-SR04, auto-brake, autonomous evasion, and all Bluetooth commands) verified live on `/dev/ttyUSB0`.

---

## 2. Repository Structure

```text
.
├── Makefile                                                  # Build, plot, sim, verify, and live observe targets
├── run_all.sh                                                # End-to-end Python model, plot, and table verification
├── README.md                                                 # Complete project documentation (this file)
├── .gitignore                                                # Excludes build caches, PDFs, and raw scratch images
├── docs/
│   ├── LAB_REPORT.md                                         # Full academic laboratory report & theoretical analysis
│   ├── SYSTEM_BLOCK_DIAGRAM.md                               # Control pipeline and fuzzy architecture specification
│   ├── VERIFICATION_REPORT.md                                # Live hardware capture, 24-step trajectory & parity matrix
│   └── WIRING_AND_SCHEMATICS.md                              # Circuit diagrams & pinout tables (L298N + KS0489 PCA9685)
├── firmware/
│   ├── include/
│   │   └── FuzzyLogicController.h                            # Header-only C++ Fuzzy Logic Controller class (2m model)
│   ├── keyes_robot_bluetooth_fuzzy/
│   │   └── keyes_robot_bluetooth_fuzzy.ino                   # PRIMARY: Keyestudio KS0489 (PCA9685 0x47) + Keyes BT + FLC
│   ├── fuzzy_obstacle_avoidance_arduino_uno/
│   │   └── fuzzy_obstacle_avoidance_arduino_uno.ino          # Standalone Arduino Uno + L298N autonomous FLC firmware
│   ├── fuzzy_obstacle_avoidance_arduino_keyes_bt/
│   │   └── fuzzy_obstacle_avoidance_arduino_keyes_bt.ino     # Standalone Arduino Uno + L298N + Keyes BT (D3/D11)
│   └── robot_hardware_diagnostic_scanner/
│       └── robot_hardware_diagnostic_scanner.ino             # Automated pin scanner for quick wiring discovery
├── simulation/
│   ├── fuzzy_controller.py                                   # Python FLC models (1-Meter Lab & 2-Meter Robot)
│   ├── generate_plots.py                                     # SVG & PNG plot generator for reports
│   ├── robot_simulation.py                                   # Terminal obstacle approach simulator & results table
│   ├── verify_parity.py                                      # C++ <-> Python 19-point parity & 24-step KS0489 simulator
│   └── observe_live_hardware.py                              # Live USB serial component detector & telemetry viewer
└── images/
    ├── membership_functions.png                              # Triangular membership functions plot (+ .svg)
    ├── flc_speed_response_curve.png                          # Smooth fuzzy vs. crisp bang-bang curve (+ .svg)
    └── system_block_diagram.png                              # Closed-loop control system block diagram (+ .svg)
```

---

## 3. Hardware Architecture & Pinout Tables

### Core Hardware Bill of Materials
| Component | Specification | Function |
|---|---|---|
| **Microcontroller** | Arduino Uno R3 (ATmega328P, CP2102 USB-UART) | Executes Fuzzy Logic Controller & Bluetooth state machine |
| **Motor Shield (Primary)** | Keyestudio KS0489 4WD TB6612 Shield (`PCA9685 @ 0x47`) | I²C 12-bit PWM + dual TB6612FNG drivers + 5V/3A `LM2596S` BEC |
| **Motor Driver (Alternative)** | L298N Dual H-Bridge Module | Supported by standalone `arduino_uno` / `arduino_keyes_bt` sketches |
| **Ultrasonic Sensor** | HC-SR04 (5V DC, 40 kHz, 2–400 cm) | Non-contact obstacle distance measurement |
| **Bluetooth Module** | Keyes / Keyestudio `HC-05`, `HC-06`, `HM-10`, or `DX-BT24` | Wireless mobile remote steering & live telemetry (`9600 baud`) |
| **Chassis & Motors** | 4WD Keyes Mechanical Arm Smart Car (4x TT geared DC motors) | Differential-drive locomotion |
| **Power Supply** | 2x 18650 Li-ion cells (`7.4V–8.4V` pack) | High-current motor power + regulated 5V logic rail |

### A. Primary Hardware Pinout — Keyestudio KS0489 4WD Shield (`keyes_robot_bluetooth_fuzzy.ino`)
| Subsystem | Arduino / Shield Interface | Configuration / Notes |
|---|---|---|
| **PCA9685 PWM Controller** | `A4 (SDA)`, `A5 (SCL)` @ I²C `0x47` | Auto-probed at boot (`0x47` + `0x70` ALLCALL; fallback `0x40`) |
| **Left Motors (`M1`, `M2`)** | PCA9685 `CH0/CH1`, `CH2/CH3` | Even = Direction (`4095` Fwd / `0` Rev); Odd = PWM (`0–3200`) |
| **Right Motors (`M3`, `M4`)** | PCA9685 `CH4/CH5`, `CH6/CH7` | Even = Direction (`4095` Fwd / `0` Rev); Odd = PWM (`0–3200`) |
| **Wheel Direction Jumpers** | Red / Blue Jumper Caps on Shield | Flip horizontal ↔ vertical to reverse an individual motor |
| **HC-SR04 Ultrasonic** | `D12 (TRIG)`, `D13 (ECHO)`, `5V`, `GND` | Plugged into shield 4-pin PH2.0 ultrasonic port |
| **Keyes Bluetooth (Primary)** | Shield `BT` Header (`D0 RX`, `D1 TX`) | `9600 baud` (`TXD → RX`, `RXD → TX`); unplug during USB upload |
| **Keyes Bluetooth (Fallback)** | `D3 (RX, INPUT_PULLUP)`, `D11 (TX)` | Optional external HC-05/HC-06 jumper wiring (`9600 baud`) |
| **Direct TB6612 Fallback** | `D4 (ML_CTRL)`, `D5 (ML_PWM)`, `D2 (MR_CTRL)`, `D6 (MR_PWM)` | Used automatically if no I²C PCA9685 is detected |

### B. Alternative Standalone L298N Pinout (`fuzzy_obstacle_avoidance_arduino_uno` / `arduino_keyes_bt`)
| Arduino Uno Pin | Connected Module Pin | Function |
|---|---|---|
| `D9` / `D10` | HC-SR04 `TRIG` / `ECHO` | Ultrasonic pulse trigger & echo timing |
| `D5` / `D7` / `D8` | L298N `ENA` (jumper removed) / `IN1` / `IN2` | Left motor PWM speed & direction |
| `D6` / `D4` / `D2` | L298N `ENB` (jumper removed) / `IN3` / `IN4` | Right motor PWM speed & direction |
| `D3` / `D11` | Keyes BT `TXD` / `RXD` (via 1kΩ/2kΩ divider) | `SoftwareSerial` Bluetooth link (`9600 baud`) |

> Full circuit diagrams and power/grounding rules are detailed in [docs/WIRING_AND_SCHEMATICS.md](docs/WIRING_AND_SCHEMATICS.md).

---

## 4. Fuzzy Logic Controller Mathematical Design

### 1. Triangular Membership Function
$$\mu(x; a, b, c) = \max\left(0, \min\left(\frac{x - a}{b - a}, \frac{c - x}{c - b}\right)\right)$$

Left-shoulder (*Near*) and right-shoulder (*Far*) boundary functions saturate at $\mu = 1.0$ beyond their peaks.

### 2. Dual Operating Universes
| Parameter | 1-Meter Lab Course Model (`FuzzyLogicController`) | 2-Meter Physical Robot Model (`FuzzyLogicController2M` / KS0489 Firmware) |
|---|---|---|
| **Distance Universe** | $d \in [0, 100]\text{ cm}$ | $d \in [0, 200]\text{ cm}$ |
| **Near** (Left Shoulder) | $(0, 0, 30)\text{ cm}$ | $(0, 0, 60)\text{ cm}$ |
| **Medium** (Triangle) | $(15, 45, 75)\text{ cm}$ | $(40, 100, 160)\text{ cm}$ |
| **Far** (Right Shoulder) | $(60, 100, 100)\text{ cm}$ | $(140, 200, 200)\text{ cm}$ |
| **Consequents (Slow / Med / Fast)** | $20\% / 60\% / 100\%$ | $20\% / 60\% / 100\%$ (Reference) · $30\% / 65\% / 100\%$ (4WD Gearbox Torque Floor) |
| **Safety Cutoff** | $d < 10\text{ cm} \Rightarrow 0\%$ | $d \le 20\text{ cm} \Rightarrow 0\%$ (Mandatory Auto-Brake / Evade) |

### 3. Fuzzy Rule Base & Weighted-Average Defuzzification
- **Rule 1:** IF *Distance* is **Near** THEN *Motor Speed* is **Slow**
- **Rule 2:** IF *Distance* is **Medium** THEN *Motor Speed* is **Medium**
- **Rule 3:** IF *Distance* is **Far** THEN *Motor Speed* is **Fast**

$$v_{\text{out}} = \frac{\mu_{\text{Near}} \cdot c_{\text{Slow}} + \mu_{\text{Medium}} \cdot c_{\text{Medium}} + \mu_{\text{Far}} \cdot c_{\text{Fast}}}{\mu_{\text{Near}} + \mu_{\text{Medium}} + \mu_{\text{Far}}}, \qquad \text{PWM}_{8\text{-bit}} = \text{round}\left(\frac{v_{\text{out}}}{100} \times 255\right)$$

On the KS0489 `PCA9685` shield, the 8-bit PWM is mapped to 12-bit resolution capped at `3200/4095`:
$$\text{PWM}_{12\text{-bit}} = \text{round}\left(\frac{\text{PWM}_{8\text{-bit}}}{255} \times 3200\right)$$

### 4. Worked Analytical Example (1-Meter Model at $d = 25\text{ cm}$)
- $\mu_{\text{Near}}(25) = \frac{30 - 25}{30 - 0} = 0.167$
- $\mu_{\text{Medium}}(25) = \frac{25 - 15}{45 - 15} = 0.333$
- $\mu_{\text{Far}}(25) = 0.000$
- $v_{\text{out}} = \frac{(0.167 \times 20) + (0.333 \times 60)}{0.167 + 0.333} = \frac{23.33}{0.50} = \mathbf{46.7\%} \implies \text{PWM} = \mathbf{119}$

---

## 5. System Diagrams & Control Curves

### Closed-Loop System Block Diagram
![System Block Diagram](images/system_block_diagram.png)

### Triangular Input Membership Functions
![Triangular Membership Functions](images/membership_functions.png)

### Fuzzy Control Surface vs. Crisp Bang-Bang Control
![Fuzzy Speed Response Curve](images/flc_speed_response_curve.png)

---

## 6. Keyes Mobile Bluetooth Control Protocol

### Supported Mobile Commands (`9600 baud`, 8N1)
Compatible with **Keyes 4WD**, **Keyestudio Arm Car**, **Arduino Bluetooth RC Car**, and **Serial Bluetooth Terminal** apps:

| Command(s) | Action | Safety / Fuzzy Behavior |
|---|---|---|
| `F` / `f` / `U` / `1` | Drive Forward | Continuous Fuzzy speed regulation; instant `BRAKE:<=20cm` stop at $\le 20\text{ cm}$ |
| `B` / `b` / `D` / `2` | Drive Backward | Always allowed (`PWM 190`) to back away from obstacles |
| `L` / `l` / `3` | Spin Left | Differential pivot (`M1/M2` reverse, `M3/M4` forward @ `PWM 185`) |
| `R` / `r` / `4` | Spin Right | Differential pivot (`M1/M2` forward, `M3/M4` reverse @ `PWM 185`) |
| `G` / `g` | Forward-Left Curve | Fuzzy speed differential with `<= 20 cm` auto-brake |
| `I` / `i` | Forward-Right Curve | Fuzzy speed differential with `<= 20 cm` auto-brake |
| `H` / `h` | Backward-Left Curve | Reverse differential turn |
| `J` / `j` | Backward-Right Curve | Reverse differential turn |
| `S` / `s` / `0` | **Stop / Emergency Halt** | Immediately stops motors and returns to `MANUAL` mode (exits `AUTO`) |
| `A` / `a` / `X` / `Y` | **Autonomous Fuzzy Mode** | Fuzzy cruise + 4-stage evasion (`120 ms` stop → `300 ms` reverse → `350 ms` turn right) |
| `M` / `m` | Manual Mode | Stops robot and restores manual Bluetooth remote control |
| `T` / `t` / `?` | Full Fuzzy Telemetry | Prints `DIST`, `MU(N/M/F)`, `SPD%`, `PWM`, `MODE`, `CMD` |
| `K` / `k` | Hardware Diagnostic | Runs full I²C bus scan (`0x08–0x77`), reports driver (`PCA9685 @ 0x47`), and raw HC-SR04 echo µs |
| `V` / `v` | Toggle 1 Hz Telemetry | Toggles compact BLE-safe 1 Hz stream (`D:45cm P:98 S`) |

### Wireless Mobile Setup Steps
1. **Unplug USB** after flashing the Arduino Uno.
2. **Plug the Keyes Bluetooth module** (`HC-05`/`HC-06`/`HM-10`/`DX-BT24`) into the KS0489 shield's **`BT` header** (`VCC→5V`, `GND→G`, `TXD→RX`, `RXD→TX`).
3. **Insert 2x charged 18650 batteries** and flip the shield's **power slide switch to ON** (confirm shield green LED and BT module LED light up).
4. **Connect from your mobile phone at `9600 baud`** (PIN `1234` or `0000` for HC-05/HC-06, or BLE connect for HM-10/DX-BT24).

---

## 7. Quickstart: Simulation, Parity & Firmware Upload

> **Note:** All Python scripts in `simulation/` run on your **laptop/PC** for modeling, plotting, parity testing, and optional USB telemetry observation. The robot itself runs **100% standalone** from its flashed C++ Arduino firmware with no laptop required.

### 1. Run Full Verification, Plots & Simulation
```bash
# Run Python self-tests, regenerate SVG/PNG plots, and print results table
./run_all.sh

# Or via Makefile targets
make all      # Generate plots, print results table, and verify C++/Python parity
make demo     # Interactive terminal obstacle approach & withdrawal animation
make verify   # Compile FuzzyLogicController.h & check 19/19 C++ <-> Python parity
make observe  # Live USB serial component detection & HC-SR04 observation (/dev/ttyUSB0)
```

### 2. Compile & Upload Primary KS0489 Firmware to Arduino Uno
*(Unplug the Bluetooth module from Pins `D0/D1` before flashing over USB.)*
```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/keyes_robot_bluetooth_fuzzy
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:uno --verify firmware/keyes_robot_bluetooth_fuzzy
```

### 3. Monitor Live Output in Your Browser (Zero Extra Software)
Plug the Arduino into USB, open any Web Serial terminal in Chrome/Edge (such as `https://googlechromelabs.github.io/serial-terminal/`), select **CP2102 USB to UART Bridge** at **`9600 baud`**, and send `K` (diagnostic) or `T` (full telemetry).

---

## 8. Live Hardware & Simulation Verification Results

### A. Live Hardware Verification on `/dev/ttyUSB0` (Verified `--verify`)
- **Microcontroller:** Arduino Uno R3 (ATmega328P, signature `1E 95 0F`, `14,064 bytes` flash / `43%`, `1,045 bytes` SRAM / `51%`)
- **I²C Bus Scan:** `DRIVER: PCA9685 FOUND @ I2C 0x47 (4WD CH0-7)` (`I2C_DEV: 0x47`, `I2C_DEV: 0x70`)
- **Real Obstacle Observations:**
  - Clear path (`200.0 cm`) → `MU(N:0% M:0% F:100%) | SPD:100% PWM:255 (PCA12: 3200)`
  - Medium range (`60–140 cm`) → `SPD:65% PWM:166 (PCA12: 2083)`
  - Near deceleration (`45 cm → 43 cm → 33.3 cm`) → `PWM:98 → 90 → 77`
  - Obstacle `<= 20 cm` (`9 cm`, `10 cm`) during manual `'F'` / `'G'` → Instant `BRAKE:<=20cm | PWM:0`
  - Obstacle at `8.7 cm` in Autonomous `'A'` / Keyes App `'Y'` → `MODE:AUTO | AUTO:EVADE`; `'S'` immediately stops and restores `MODE:MANUAL`

### B. Cross-Language & Build Verification Summary
| Check | Target | Result |
|---|---|---|
| **C++ ↔ Python Parity** | `firmware/include/FuzzyLogicController.h` vs `simulation/fuzzy_controller.py` | **19/19 Exact Match (`0–200 cm`)** |
| **1-Meter Worked Point** | `FuzzyLogicController.compute(25.0)` | **`46.7%` / `PWM 119` (PASS)** |
| **All 4 Firmware Sketches** | `keyes_robot_bluetooth_fuzzy`, `arduino_uno`, `arduino_keyes_bt`, `diagnostic_scanner` | **4/4 Compiled Cleanly** |
| **24-Step KS0489 Trajectory** | `200 cm → 5 cm → 200 cm` (`8-bit PWM` & `12-bit PCA9685`) | **24/24 States Verified** |

Full timestamped hardware captures and tables are archived in [docs/VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md).

---

## 9. Troubleshooting Guide

| Symptom | Cause | Resolution |
|---|---|---|
| **Wheels do not spin at all** | USB only supplies 5V logic, or using a non-PCA9685 sketch on KS0489 | Insert charged 2x 18650 batteries, flip the shield **power switch ON**, and ensure `keyes_robot_bluetooth_fuzzy.ino` (`PCA9685 @ 0x47`) is uploaded |
| **One wheel spins backward on `'F'`** | Motor polarity on that channel is inverted | Flip that motor's **red/blue jumper cap** on the KS0489 shield between horizontal and vertical (no code edit needed) |
| **`avrdude: stk500_getsync()` upload error** | Bluetooth module is occupying Hardware Serial `D0/D1` | Unplug the Bluetooth module from the `BT` header, upload via USB, then plug it back in |
| **Phone connects but robot ignores commands** | Wrong baud rate or app sending unsupported characters | Ensure Bluetooth terminal/app uses **`9600 baud`** and sends standard characters (`F/B/L/R/S/A/M`) |
| **Arduino resets when motors start** | Low battery voltage / inrush brownout | Charge 18650 cells (`>= 7.4V`), verify common ground, and keep the firmware's soft-start & `3200/4095` PWM cap |

---

## 10. Documentation & Issue Tracker

- **Laboratory Report:** [docs/LAB_REPORT.md](docs/LAB_REPORT.md)
- **Hardware Wiring & Schematics (L298N + KS0489):** [docs/WIRING_AND_SCHEMATICS.md](docs/WIRING_AND_SCHEMATICS.md)
- **System Block Diagram:** [docs/SYSTEM_BLOCK_DIAGRAM.md](docs/SYSTEM_BLOCK_DIAGRAM.md)
- **Live Verification & Observation Report:** [docs/VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md)
- **GitHub Issues:** All **14 project issues** ([#1](https://github.com/ECE-Group4/Fuzzy-Logic-Obstacle-Avoidance-Robot/issues/1)–[#14](https://github.com/ECE-Group4/Fuzzy-Logic-Obstacle-Avoidance-Robot/issues/14)) are tracked and resolved (`Closed as completed`).
