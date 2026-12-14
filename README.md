# Fuzzy Logic Obstacle Avoidance Robot (Keyestudio KS0489 4WD)

**Institution:** Kirinyaga University — School of Engineering and Technology  
**Department:** Engineering and Building Sciences  
**Course:** EEE 2420 — Artificial Intelligence and Logic  
**Group 4:** Issah Bakari (`EE100/G/18945/23`), Mwiti Edwin Mwenda (`EE100/G/17926/23`), Kones Mordecai Kitiabu (`EE100/G/18424/23`)  
**Repository:** `https://github.com/ECE-Group4/Fuzzy-Logic-Obstacle-Avoidance-Robot`

A complete, hardware-verified autonomous 4WD mobile robot that regulates forward wheel speed continuously using a **Triangular Fuzzy Logic Controller (FLC)** running on an **Arduino Uno R3 (ATmega328P)** with a **Keyestudio KS0489 4WD Motor Driver Shield (`PCA9685 @ I²C 0x47` + Dual `TB6612FNG`)** and an **HC-SR04** ultrasonic sensor (`TRIG = D12`, `ECHO = D13`).

Unlike crisp bang-bang control (*"full speed if `d > 20 cm`, instant stop if `d <= 20 cm`"*), overlapping triangular membership functions and weighted-average defuzzification produce smooth, plateau-free deceleration across `140 cm → 21 cm` followed by a reliable safety stop at `d <= 20 cm`.

---

## Table of Contents

1. [Key Features](#1-key-features)
2. [Repository Structure](#2-repository-structure)
3. [Hardware Architecture & Pinout](#3-hardware-architecture--pinout)
4. [System Architecture & Control Pipeline](#4-system-architecture--control-pipeline)
5. [Fuzzy Logic Controller Mathematical Specification](#5-fuzzy-logic-controller-mathematical-specification)
6. [Expected Outputs & Control Surface](#6-expected-outputs--control-surface)
7. [Firmware Operation & USB Serial Commands](#7-firmware-operation--usb-serial-commands)
8. [Quickstart: Simulation, Parity, Build & Upload](#8-quickstart-simulation-parity-build--upload)
9. [End-to-End Software & Live Hardware Verification](#9-end-to-end-software--live-hardware-verification)
10. [Troubleshooting Guide](#10-troubleshooting-guide)
11. [Documentation & Issue Tracker](#11-documentation--issue-tracker)

---

## 1. Key Features

- **Zero-Dependency KS0489 `PCA9685` I²C Motor Driver (`0x47`):** Auto-probes I²C address `0x47` (fallback `0x40`) using standard `<Wire.h>` only—no external Adafruit library required—driving all 4 TT gearmotors (`M1–M4` on `CH0–CH7`) with a `3200 / 4095` (~78.1%) 12-bit PWM voltage cap to protect 6 V motors on 2S 18650 packs, plus automatic fallback to direct TB6612 pins (`D4/D5`, `D2/D6`).
- **Mirrored 4WD Polarity Compensation & Single-Wheel Self-Test (`'W'`):** Left (`M1/M2`, `CH0–CH3`) and Right (`M3/M4`, `CH4–CH7`) motors are mounted 180° mirrored on the chassis. Per-channel invert flags (`INVERT_M1_CH0 = true`, `INVERT_M2_CH2 = true`, `INVERT_M3_CH4 = false`, `INVERT_M4_CH6 = false`) align all four wheels to drive straight forward instead of spinning in place.
- **Plateau-Free Triangular Fuzzy Logic Controller:** Full overlap between `Near (0, 0, 80)`, `Medium (20, 80, 140)`, and `Far (80, 140, 140)` guarantees strictly monotonic deceleration across every single centimeter from `140 cm` down to `21 cm`, with a mandatory `0%` safety cutoff at `d <= 20 cm`.
- **Noise-Immune HC-SR04 Acquisition (`D12/D13`):** Enforces `65 ms` ping spacing (strictly above HC-SR04's `60 ms` echo settling spec), automatic stuck-HIGH `ECHO` pin recovery, a `30 ms` `pulseIn()` timeout, a 3-sample rolling median filter (`median3`), 3-timeout dropout holding (prevents surging into obstacles on isolated missed echoes), and close-range `< 2 cm` clamping to `2.0 cm`.
- **Standalone Autonomous Mode (Bluetooth Disabled):** Boots directly into **Autonomous Fuzzy Logic Mode** after a 2-second safety hold with `<SoftwareSerial.h>` and manual Bluetooth code removed—freeing SRAM (`558 bytes / 27%`) and keeping ATmega328P interrupts clean for ultrasonic timing.
- **Slow-and-Stop Default + Optional Evade (`'E'`):** Defaults to clean fuzzy deceleration and full stop-and-hold at `d <= 20 cm`; sending `'E'` over USB serial toggles non-blocking evasive roaming (`800 ms` Stop → `320 ms` Reverse at 60% → `360 ms` Pivot Right).
- **Live 4 Hz Fuzzy Inference Telemetry & On-MCU Self-Test (`'Z'`):** Streams real-time distance, membership degrees `MF[N, M, F]`, fired rules, output speed `%`, `PWM8`, `PCA12`, and state over `9600 baud` USB serial.
- **Verified End-to-End:** `27/27` exact C++ ↔ Python numerical parity, header byte-sync verification, strict monotonicity proof, and live physical ATmega328P verification (`15/15` rows, `0` mismatches) over `/dev/ttyUSB0`.

---

## 2. Repository Structure

```text
.
├── Makefile                                            # Plot, simulation, parity & live hardware observe targets
├── run_all.sh                                          # End-to-end self-test, parity check, plot gen & table script
├── README.md                                           # Complete project documentation (this file)
├── .gitignore                                          # Excludes build caches, PDFs, raw scratch images & temp drafts
├── EEE2420_Lab1_Fuzzy_Logic_Robot_Report_Revised.docx  # Formatted EEE 2420 Lab 1 Word report submission
├── docs/
│   ├── LAB_REPORT.md                                   # Complete practical laboratory report & mathematical analysis
│   ├── SYSTEM_BLOCK_DIAGRAM.md                         # Closed-loop Mermaid architecture & 6-stage control pipeline
│   ├── VERIFICATION_REPORT.md                          # C++/Python parity matrix & live ATmega328P hardware log
│   └── WIRING_AND_SCHEMATICS.md                        # KS0489 PCA9685 pinout, motor polarity, jumpers & power rail
├── firmware/
│   ├── include/
│   │   └── FuzzyLogicController.h                      # Shared header-only C++ Fuzzy Logic Controller library
│   ├── keyes_robot_bluetooth_fuzzy/
│   │   ├── keyes_robot_bluetooth_fuzzy.ino             # Main standalone autonomous KS0489 4WD FLC Arduino sketch
│   │   └── FuzzyLogicController.h                      # Byte-identical synced copy for standalone Arduino IDE builds
│   └── robot_hardware_diagnostic_scanner/
│       └── robot_hardware_diagnostic_scanner.ino       # I2C PCA9685 & HC-SR04 pin discovery diagnostic sketch
├── simulation/
│   ├── fuzzy_controller.py                             # Python reference FLC model (exact C++ parity + self-tests)
│   ├── generate_plots.py                               # Generates publication SVG & PNG plots in images/
│   ├── observe_live_hardware.py                        # Live USB serial hardware observer & MCU self-test verifier
│   ├── robot_simulation.py                             # Expected outputs table & 24-step approach/withdrawal demo
│   └── verify_parity.py                                # Automated C++ <-> Python parity, header sync & monotonicity
└── images/
    ├── membership_functions.png / .svg                 # Triangular input membership functions (0..200 cm)
    ├── flc_speed_response_curve.png / .svg             # Smooth FLC control surface vs crisp bang-bang step
    └── system_block_diagram.png / .svg                 # Closed-loop KS0489 hardware & fuzzy control diagram
```

---

## 3. Hardware Architecture & Pinout

### 3.1 Bill of Materials

| Subsystem | Component | Power / Interface | Role |
|---|---|---|---|
| **Microcontroller** | Arduino Uno R3 (ATmega328P, 16 MHz) | 5 V regulated from KS0489 shield | Executes HC-SR04 median filter & Fuzzy Logic Controller |
| **Motor Driver Shield** | Keyestudio KS0489 4WD Shield | I²C (`A4 = SDA`, `A5 = SCL`) @ `0x47` | PCA9685 12-bit PWM controller driving dual TB6612FNG H-bridges |
| **Ultrasonic Sensor** | HC-SR04 (40 kHz, 2–400 cm) | 5 V, `TRIG = D12`, `ECHO = D13` | Measures obstacle distance every `65 ms` |
| **Drive Motors** | 4× 6 V 1:48 TT DC Gearmotors | PCA9685 `CH0–CH7` (2-pin JST ports) | 4WD differential skid-steer propulsion |
| **Power Supply** | 2× 18650 Li-ion cells (2S) | 7.4 V nominal / 8.4 V full charge | Powers motors via TB6612FNG; LM2596S buck supplies 5 V logic |
| **USB Serial Link** | Onboard USB-UART (`D0/D1`) | `9600 baud` (`/dev/ttyUSB0`) | Flashing, live 4 Hz fuzzy telemetry, diagnostics & wheel check |

### 3.2 Keyestudio KS0489 Pinout & Motor Polarity Map

| Signal / Motor | Arduino Pin / PCA9685 Channel | Firmware Polarity & Function |
|---|---|---|
| **I²C SDA** | `A4` | Serial data to PCA9685 (`0x47`, ALLCALL `0x70`) |
| **I²C SCL** | `A5` | Serial clock to PCA9685 (`0x47`, 100 kHz) |
| **M1 (Left Front)** | `CH0` (DIR), `CH1` (PWM) | `INVERT_M1_CH0 = true` (`CH0 = 0` Fwd / `4095` Rev); `CH1 = 0..3200` |
| **M2 (Left Rear)** | `CH2` (DIR), `CH3` (PWM) | `INVERT_M2_CH2 = true` (`CH2 = 0` Fwd / `4095` Rev); `CH3 = 0..3200` |
| **M3 (Right Front)** | `CH4` (DIR), `CH5` (PWM) | `INVERT_M3_CH4 = false` (`CH4 = 4095` Fwd / `0` Rev); `CH5 = 0..3200` |
| **M4 (Right Rear)** | `CH6` (DIR), `CH7` (PWM) | `INVERT_M4_CH6 = false` (`CH6 = 4095` Fwd / `0` Rev); `CH7 = 0..3200` |
| **HC-SR04 TRIG** | `D12` | 10 µs ultrasonic trigger pulse |
| **HC-SR04 ECHO** | `D13` | Echo pulse width (`pulseIn`, `30 ms` timeout + stuck-HIGH recovery) |
| **Direct Fallback** | `D4/D5` (Left), `D2/D6` (Right) | Auto-selected if no PCA9685 is detected at `0x47` or `0x40` |

### 3.3 Power & Motor Protection

- **PWM Capping (`3200 / 4095`):** Limits effective motor duty cycle to ~78.1% so freshly charged 2S 18650 cells (~8.4 V) stay safe for 6 V-rated TT DC gearmotors.
- **2-Second Boot Hold:** Holds all 8 PCA9685 motor channels at `0` for `2000 ms` on power-up so battery voltage stabilizes and the operator can set the robot on the floor or send `'P'`/`'W'` safely.

---

## 4. System Architecture & Control Pipeline

```mermaid
flowchart LR
    US["HC-SR04 Ultrasonic Sensor<br/>(TRIG=D12, ECHO=D13)<br/>65 ms ping + median3 + dropout guard"] -->|"Filtered Distance d<br/>[0, 200] cm"| FZ["Fuzzifier<br/>Triangular MFs<br/>Near / Med / Far"]
    FZ -->|"μ_Near, μ_Med, μ_Far"| RB["Rule Base<br/>R1: Near→30%<br/>R2: Med→60%<br/>R3: Far→100%"]
    RB -->|"Rule Weights<br/>w1, w2, w3"| DF["Defuzzifier<br/>Weighted Average<br/>v_out → PWM8 → PCA12"]
    DF -->|"I2C (0x47)<br/>A4/A5"| MD["Keyestudio KS0489 Shield<br/>PCA9685 12-bit PWM +<br/>Dual TB6612FNG"]
    MD -->|"CH0–CH7<br/>(capped 3200/4095)"| MT["4x TT DC Gearmotors<br/>(4WD Mirrored Polarity)"]
    MT -.->|"Robot Motion"| ENV["Obstacle / Lab Floor"]
    ENV -.->|"40 kHz Echo"| US
    DF -.->|"9600 baud USB Serial"| TEL["Live 4 Hz Fuzzy Telemetry<br/>(d, MFs, Rules, Speed%, PWM)"]
```

![System Block Diagram](images/system_block_diagram.png)

Every `65 ms`, the Arduino runs a 6-stage loop: (1) HC-SR04 measurement + stuck-HIGH recovery + 3-sample median + 3-timeout dropout guard, (2) mandatory safety cutoff check (`d <= 20 cm`), (3) triangular fuzzification, (4) linguistic rule evaluation, (5) weighted-average defuzzification + PWM8/PCA12 scaling, and (6) I²C PCA9685 motor actuation (with redundant-write caching) + 4 Hz serial telemetry. See [docs/SYSTEM_BLOCK_DIAGRAM.md](docs/SYSTEM_BLOCK_DIAGRAM.md) for full pipeline details.

---

## 5. Fuzzy Logic Controller Mathematical Specification

### 5.1 Input Triangular Membership Functions ($U = [0, 200]\text{ cm}$)

$$\mu_{\text{tri}}(x; a, b, c) = \max\left(0,\; \min\left(\frac{x - a}{b - a},\; \frac{c - x}{c - b}\right)\right)$$

| Fuzzy Set | Shape | Parameters $(a, b, c)$ | Piecewise Equation | Active Range |
|---|---|---|---|---|
| **Near** | Left-shoulder triangle | $(0,\; 0,\; 80)\text{ cm}$ | $\mu_{\text{Near}}(d) = \max\left(0,\; \min\left(1,\; \frac{80 - d}{80}\right)\right)$ | $[0,\; 80)\text{ cm}$ |
| **Medium** | Symmetric triangle | $(20,\; 80,\; 140)\text{ cm}$ | $\mu_{\text{Medium}}(d) = \max\left(0,\; \min\left(\frac{d - 20}{60},\; \frac{140 - d}{60}\right)\right)$ | $(20,\; 140)\text{ cm}$ |
| **Far** | Right-shoulder triangle | $(80,\; 140,\; 140)\text{ cm}$ | $\mu_{\text{Far}}(d) = \max\left(0,\; \min\left(1,\; \frac{d - 80}{60}\right)\right)$ | $(80,\; 200]\text{ cm}$ |

Because adjacent membership functions overlap completely across `(20, 80) cm` and `(80, 140) cm` (each triangle's base meets its neighbor's peak), two rules always blend smoothly across the entire deceleration zone with **zero flat plateaus**.

![Triangular Membership Functions](images/membership_functions.png)

### 5.2 Rule Base & Output Singletons

| Rule | Antecedent (IF) | Consequent (THEN) | Output Speed | 8-bit PWM | KS0489 PCA12 |
|---|---|---|---:|---:|---:|
| **Safety** | $d \le 20\text{ cm}$ | **Stop** (hold / optional evade `'E'`) | `0.0%` | `0` | `0` |
| **Rule 1 (R1)** | Distance is **Near** | Speed is **Slow** | `30.0%` | `77` | `966` |
| **Rule 2 (R2)** | Distance is **Medium** | Speed is **Medium** | `60.0%` | `153` | `1920` |
| **Rule 3 (R3)** | Distance is **Far** | Speed is **Fast** | `100.0%` | `255` | `3200` |

> `Slow = 30%` is chosen above the ~25% static-friction stall floor of the four 1:48 TT gearboxes so low-speed creep remains smooth on terrazzo lab floors.

### 5.3 Weighted-Average Defuzzification & PWM Conversion

$$v_{\text{out}} = \frac{\mu_{\text{Near}} \cdot 30 + \mu_{\text{Medium}} \cdot 60 + \mu_{\text{Far}} \cdot 100}{\mu_{\text{Near}} + \mu_{\text{Medium}} + \mu_{\text{Far}}}$$

$$\text{PWM}_8 = \left\lfloor \frac{v_{\text{out}}}{100} \times 255 + 0.5 \right\rfloor, \qquad \text{PCA}_{12} = \left\lfloor \frac{\text{PWM}_8 \times 3200}{255} \right\rfloor$$

### 5.4 Worked Hand Calculations

- **Example 1 — $d = 50\text{ cm}$ (Near–Medium overlap):**
  - $\mu_{\text{Near}}(50) = \frac{80 - 50}{80} = 0.375$, $\quad \mu_{\text{Medium}}(50) = \frac{50 - 20}{60} = 0.500$, $\quad \mu_{\text{Far}}(50) = 0$
  - Fired rules: **R1** and **R2**
  - $v_{\text{out}} = \frac{0.375(30) + 0.500(60)}{0.375 + 0.500} = \frac{41.25}{0.875} = \mathbf{47.14\%} \implies \text{PWM}_8 = \mathbf{120}, \; \text{PCA}_{12} = \mathbf{1505}$

- **Example 2 — $d = 110\text{ cm}$ (Medium–Far overlap):**
  - $\mu_{\text{Near}}(110) = 0$, $\quad \mu_{\text{Medium}}(110) = \frac{140 - 110}{60} = 0.500$, $\quad \mu_{\text{Far}}(110) = \frac{110 - 80}{60} = 0.500$
  - Fired rules: **R2** and **R3**
  - $v_{\text{out}} = \frac{0.500(60) + 0.500(100)}{0.500 + 0.500} = \mathbf{80.0\%} \implies \text{PWM}_8 = \mathbf{204}, \; \text{PCA}_{12} = \mathbf{2560}$

---

## 6. Expected Outputs & Control Surface

![Fuzzy Speed Response Curve](images/flc_speed_response_curve.png)

| Distance (cm) | $\mu_{\text{Near}}$ | $\mu_{\text{Med}}$ | $\mu_{\text{Far}}$ | Active Rules | Speed (%) | PWM8 | PCA12 | Robot Behavior |
|---:|---:|---:|---:|---|---:|---:|---:|---|
| `10.0` | `0.875` | `0.000` | `0.000` | `SAFETY_STOP (d<=20cm)` | `0.0%` | `0` | `0` | Safety Stop & Hold / Evade |
| `20.0` | `0.750` | `0.000` | `0.000` | `SAFETY_STOP (d<=20cm)` | `0.0%` | `0` | `0` | Safety Stop & Hold / Evade |
| `21.0` | `0.738` | `0.017` | `0.000` | `R1(Near->30%) + R2(Med->60%)` | `30.7%` | `78` | `978` | Minimum smooth crawl |
| `25.0` | `0.688` | `0.083` | `0.000` | `R1(Near->30%) + R2(Med->60%)` | `33.2%` | `85` | `1066` | Near–Med deceleration |
| `35.0` | `0.562` | `0.250` | `0.000` | `R1(Near->30%) + R2(Med->60%)` | `39.2%` | `100` | `1254` | Smooth low-speed approach |
| `50.0` | `0.375` | `0.500` | `0.000` | `R1(Near->30%) + R2(Med->60%)` | `47.1%` | `120` | `1505` | Worked Example 1 |
| `65.0` | `0.188` | `0.750` | `0.000` | `R1(Near->30%) + R2(Med->60%)` | `54.0%` | `138` | `1731` | Decelerating toward slow zone |
| `80.0` | `0.000` | `1.000` | `0.000` | `R2(Med->60%)` | `60.0%` | `153` | `1920` | Medium cruise (peak) |
| `95.0` | `0.000` | `0.750` | `0.250` | `R2(Med->60%) + R3(Far->100%)` | `70.0%` | `179` | `2246` | Med–Far transition |
| `110.0` | `0.000` | `0.500` | `0.500` | `R2(Med->60%) + R3(Far->100%)` | `80.0%` | `204` | `2560` | Worked Example 2 |
| `125.0` | `0.000` | `0.250` | `0.750` | `R2(Med->60%) + R3(Far->100%)` | `90.0%` | `230` | `2886` | High-speed approach |
| `140.0` | `0.000` | `0.000` | `1.000` | `R3(Far->100%)` | `100.0%` | `255` | `3200` | Full cruise (clear) |
| `200.0` | `0.000` | `0.000` | `1.000` | `R3(Far->100%)` | `100.0%` | `255` | `3200` | Full cruise (max range) |

---

## 7. Firmware Operation & USB Serial Commands

On power-up, the robot probes the KS0489 `PCA9685` at `0x47`, primes the 3-sample HC-SR04 median filter, prints a diagnostic summary, waits `2.0 s` with motors OFF, and starts **Autonomous Fuzzy Logic Mode** automatically (no Bluetooth or phone app required).

### USB Serial Command Reference (`9600 baud`)

| Command | Action |
|---|---|
| `A` / `a` | Enter **Autonomous Fuzzy Logic Mode** (default on boot) |
| `P` / `p` / `S` / `s` / `0` | **Bench Pause / Emergency Stop** (motors OFF, live fuzzy sensor telemetry stays active) |
| `E` / `e` | Toggle **Evade Mode** (`OFF` = Slow-and-Stop & Hold at `<= 20 cm`, `ON` = `800 ms` Stop → `320 ms` Reverse → `360 ms` Pivot Right) |
| `W` / `w` | **Single-Wheel Polarity Test** (lift robot first; drives `M1 → M2 → M3 → M4` forward sequentially for `800 ms` each) |
| `K` / `k` | Print **Hardware Diagnostic Report** (I²C bus devices, PCA9685 live channel PWM/DIR registers, HC-SR04 raw echo & median) |
| `Z` / `z` | Print **12-Point On-MCU Fuzzy Verification Table** computed live on the ATmega328P |
| `T` / `t` / `?` | Print a single verbose fuzzy inference line immediately |
| `V` / `v` | Cycle telemetry rate (`VERBOSE 4 Hz` → `COMPACT 1 Hz` → `OFF`) |

### Sample Live Serial Telemetry (`4 Hz`)

```text
d=140.0cm | MF[N=0.00 M=0.00 F=1.00] | Rules[R3(Far->100%)] | Out:100.0% PWM8=255 PCA12=3200 | AUTO_FUZZY
d=110.0cm | MF[N=0.00 M=0.50 F=0.50] | Rules[R2(Med->60%) + R3(Far->100%)] | Out: 80.0% PWM8=204 PCA12=2560 | AUTO_FUZZY
d= 50.0cm | MF[N=0.38 M=0.50 F=0.00] | Rules[R1(Near->30%) + R2(Med->60%)] | Out: 47.1% PWM8=120 PCA12=1505 | AUTO_FUZZY
d=  4.7cm | MF[N=0.94 M=0.00 F=0.00] | Rules[SAFETY_STOP(<=20cm->0%)] | Out:  0.0% PWM8=  0 PCA12=   0 | AUTO_STOP
```

---

## 8. Quickstart: Simulation, Parity, Build & Upload

### 8.1 Run Full Python Tests, C++ Parity & Plot Regeneration

```bash
./run_all.sh
# or using Make:
make all      # Generates SVG/PNG plots, prints outputs table, runs 27/27 C++<->Python parity
make demo     # Runs 24-step obstacle approach & withdrawal simulation
make verify   # Runs header sync, C++<->Python parity, and monotonicity checks only
```

### 8.2 Compile & Upload Firmware to Arduino Uno R3

> If a Bluetooth module is still physically plugged into the KS0489 `BT` header (`D0/D1`), remove it before uploading over USB.

```bash
# Compile for Arduino Uno R3
arduino-cli compile --fqbn arduino:avr:uno firmware/keyes_robot_bluetooth_fuzzy

# Upload and verify flash over USB
arduino-cli upload --fqbn arduino:avr:uno -p /dev/ttyUSB0 --verify firmware/keyes_robot_bluetooth_fuzzy
```

*(Alternatively, open `firmware/keyes_robot_bluetooth_fuzzy/keyes_robot_bluetooth_fuzzy.ino` directly in Arduino IDE—its synced `FuzzyLogicController.h` copy sits in the same folder—select **Arduino Uno**, and click **Upload**.)*

### 8.3 Live Hardware Verification & Bench Demonstration

```bash
# Live diagnostic ('K'), on-MCU self-test ('Z') vs Python, and 20 live telemetry frames:
python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 20 --self-test

# Or via Make:
make observe

# Bench mode (motors held OFF while moving an obstacle from 150 cm to 15 cm):
python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --bench --frames 30
```

---

## 9. End-to-End Software & Live Hardware Verification

### 9.1 Software & Mathematical Invariants (`python3 simulation/verify_parity.py`)

| Check | Result |
|---|---|
| **Header Synchronization** (`firmware/include/FuzzyLogicController.h` vs sketch copy) | **PASS** (byte-identical) |
| **C++ ↔ Python Exact Parity** (`27` distances across `0–200 cm`) | **PASS** (`27/27` exact match) |
| **Mandatory Safety Cutoff** (`0–20 cm`) | **PASS** (`0.0%`, `PWM8=0`, `PCA12=0`, `isStopped=true`) |
| **Strict Monotonicity** (`21–140 cm`, 1 cm steps) | **PASS** (zero flat plateaus) |

### 9.2 Physical Hardware Verification (`2026-12-14`, Arduino Uno R3 + KS0489 on `/dev/ttyUSB0`)

| Check | Live Observed Output | Status |
|---|---|---|
| **Firmware Build (`arduino:avr:uno`)** | `13,928 bytes (43%)` flash, `558 bytes (27%)` SRAM | **PASS** |
| **Flash Upload & Verify** | `arduino-cli upload --verify -p /dev/ttyUSB0` | **PASS** |
| **I²C PCA9685 Motor Driver** | `PCA9685 FOUND @ I2C 0x47` + `0x70` ALLCALL (`cap=3200`) | **PASS** |
| **HC-SR04 Ultrasonic (`D12/D13`)** | Live echo `267 µs` (`4.6–4.8 cm`, `timeouts=0`) | **PASS** |
| **ATmega328P Live Self-Test (`'Z'`)** | `15/15` MCU rows verified against Python (`0` mismatches) | **PASS** |
| **Live Safety Cutoff (`d <= 20 cm`)** | Obstacle at `4.7 cm` held all 4 motor channels at `0` (`AUTO_STOP`) | **PASS** |

Full verification tables and logs are recorded in [docs/VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md).

---

## 10. Troubleshooting Guide

| Symptom | Cause | Fix |
|---|---|---|
| **Robot spins in place instead of going forward** | Mirrored left/right 4WD TT motor mounting polarity mismatch | Firmware sets `INVERT_M1_CH0 = true`, `INVERT_M2_CH2 = true`, `INVERT_M3_CH4 = false`, `INVERT_M4_CH6 = false`. Lift the robot and send `'W'` at `9600 baud` to inspect `M1–M4` individually, or rotate the motor's jumper pair 90° on the KS0489 shield. |
| **Robot drives straight backward** | `CH0–3` and `CH4–7` plugged to opposite sides of chassis | Swap the 4 flags at the top of `keyes_robot_bluetooth_fuzzy.ino` (`CH0/CH2 = false`, `CH4/CH6 = true`) and re-upload. |
| **Wheels do not move at all** | Shield power switch OFF, depleted 18650 pack, or obstacle within `<= 20 cm` | Check `K` diagnostic output: verify `PCA9685 FOUND @ I2C 0x47` and confirm `median > 20 cm`. |
| **Robot stalls/hums at low speed** | Duty cycle below TT gearbox static friction | Keep `FuzzyLogicController::SPEED_SLOW = 30.0f` (`PWM8 >= 77`, `PCA12 >= 966`) and charge 18650 cells (`>= 7.4 V`). |
| **HC-SR04 stuck at 0 cm or erratic spikes** | Clone HC-SR04 stuck-HIGH echo or < 60 ms ping rate | Firmware enforces `65 ms` pacing, stuck-HIGH pin reset, 3-sample median, and 3-timeout dropout protection. Check `D12 (TRIG)` / `D13 (ECHO)` header seating. |
| **Upload fails (`avrdude: stk500_recv`)** | Serial port busy or BT module attached to `D0/D1` | Close Serial Monitor / `observe_live_hardware.py` and unplug anything on `D0/D1` before flashing. |

---

## 11. Documentation & Issue Tracker

- **Full Practical Report:** [docs/LAB_REPORT.md](docs/LAB_REPORT.md) (and formatted Word copy: `EEE2420_Lab1_Fuzzy_Logic_Robot_Report_Revised.docx`)
- **System Architecture & 6-Stage Pipeline:** [docs/SYSTEM_BLOCK_DIAGRAM.md](docs/SYSTEM_BLOCK_DIAGRAM.md)
- **Hardware Wiring, Pinout & Jumpers:** [docs/WIRING_AND_SCHEMATICS.md](docs/WIRING_AND_SCHEMATICS.md)
- **Parity & Live Hardware Verification Log:** [docs/VERIFICATION_REPORT.md](docs/VERIFICATION_REPORT.md)
- **Hardware Diagnostic Scanner Sketch:** [firmware/robot_hardware_diagnostic_scanner/robot_hardware_diagnostic_scanner.ino](firmware/robot_hardware_diagnostic_scanner/robot_hardware_diagnostic_scanner.ino)
- **GitHub Issues:** Tracked and resolved in the repository Issues tab (`#1`–`#21`), covering hardware discovery, plateau-free triangular FLC tuning, ultrasonic dropout hardening, standalone autonomous firmware, mirrored 4WD polarity fix, live hardware verification, and documentation updates.
