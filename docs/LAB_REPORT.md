# EEE 2420 — Artificial Intelligence and Logic
# Practical Report: Obstacle Avoidance Robot Using Triangular Fuzzy Membership Functions

**Institution:** Kirinyaga University — School of Engineering and Technology  
**Department:** Engineering and Building Sciences  
**Course:** EEE 2420 — Artificial Intelligence and Logic  
**Group 4 Members:**
- Issah Bakari (`EE100/G/18945/23`)
- Mwiti Edwin Mwenda (`EE100/G/17926/23`)
- Kones Mordecai Kitiabu (`EE100/G/18424/23`)

**GitHub Repository:** `https://github.com/ECE-Group4/Fuzzy-Logic-Obstacle-Avoidance-Robot`

---

## 1. Aim and Objectives

The goal of this practical was to design, program, and test an autonomous obstacle-avoidance robot that adjusts its motor speed smoothly according to obstacle distance using **triangular fuzzy membership functions** and an ultrasonic sensor.

Specifically, our objectives were to:
1. Measure obstacle distance in front of the robot using an HC-SR04 ultrasonic sensor.
2. Convert the raw distance measurement into overlapping triangular fuzzy sets (`Near`, `Medium`, `Far`).
3. Apply a simple linguistic rule base and weighted-average defuzzification to compute a continuous motor speed command instead of an abrupt on/off threshold.
4. Implement the fuzzy controller directly on our Keyestudio KS0489 4WD Arduino Uno robot, stream live membership degrees, active rules, and PWM outputs for verification, and test the robot autonomously against physical obstacles.

---

## 2. Background: Why Fuzzy Control Instead of Crisp Thresholds

With a basic crisp (if/else) controller, the robot drives at full speed until distance drops below one fixed cutoff (for example, `d <= 20 cm`) and then suddenly cuts motor power to zero. On a 4WD robot running on smooth terrazzo flooring, that sudden stop causes wheel skid, forward sliding into the obstacle, and mechanical strain on the plastic TT gearboxes.

Fuzzy logic replaces the single sharp boundary with overlapping linguistic sets. As an obstacle gets closer, the measured distance gradually shifts from `Far` to `Medium` and then to `Near`. Because adjacent triangular membership functions overlap, two rules can fire at the same time with different weights, producing a smooth, proportional reduction in wheel speed before the robot reaches the `20 cm` safety stop point.

---

## 3. Hardware Setup

We built and tested the controller on our **Keyestudio KS0489 4WD Robot Car** chassis. During early bench testing, simple digital pin motor sketches failed to move the wheels because the KS0489 shield does not use an L298N driver; an I2C bus scan confirmed that the shield drives all four motors through an onboard **PCA9685** 12-bit PWM chip at I2C address **`0x47`** connected to two **TB6612FNG** dual H-bridge drivers.

| Component | Details | Connection |
|---|---|---|
| **Microcontroller** | Arduino Uno R3 (ATmega328P, 16 MHz) | Mounted under KS0489 shield |
| **Motor Driver Shield** | Keyestudio KS0489 (`PCA9685` + Dual `TB6612FNG`) | Hardware I2C (`A4 = SDA`, `A5 = SCL`), address `0x47` |
| **Motors** | 4× 6 V 1:48 TT DC gearmotors (4WD) | PCA9685 `CH0–CH3` (Left `M1/M2`), `CH4–CH7` (Right `M3/M4`) |
| **Ultrasonic Sensor** | HC-SR04 (40 kHz, 2–400 cm) | `TRIG = D12`, `ECHO = D13`, 5 V & GND |
| **Power Supply** | 2× 18650 Li-ion cells in series (7.4–8.4 V) | Shield power switch; onboard LM2596S supplies 5 V logic |
| **USB Serial Telemetry** | Arduino Uno USB UART (`9600 baud`) | `D0 (RX)` / `D1 (TX)` for live 4 Hz fuzzy traces & diagnostics (Bluetooth disabled for standalone operation) |

Two practical hardware protection choices were included in our code:
- **12-bit PWM capping (`3200 / 4095`):** Two charged 18650 cells deliver up to `8.4 V` to `6 V` TT motors, so we capped the maximum PCA9685 PWM count at `3200` (~78.1%).
- **2-second startup hold:** On power-up, all motor channels stay at `0` for 2 seconds so the robot can be placed safely on the floor before autonomous driving starts.

![System Block Diagram](../images/system_block_diagram.png)

*Figure 1: Closed-loop system architecture of the KS0489 4WD fuzzy logic robot.*

---

## 4. Fuzzy Logic Controller Design

### 4.1 Input Variable and Triangular Membership Functions

The ultrasonic reading $d$ is clamped to the universe of discourse $U = [0, 200]\text{ cm}$. A standard triangular membership function with vertices $(a, b, c)$ is defined as:

$$\mu_{\text{tri}}(x; a, b, c) = \max\left(0, \min\left(\frac{x - a}{b - a}, \frac{c - x}{c - b}\right)\right)$$

For our robot, we chose three overlapping triangular sets that cover the active deceleration zone `(20 cm, 140 cm)` continuously with no flat dead zones:

| Fuzzy Set | Shape | Parameters $(a, b, c)$ | Piecewise Equation |
|---|---|---|---|
| **Near** | Left-shoulder triangle | $(0, 0, 80)\text{ cm}$ | $\mu_{\text{Near}}(d) = \frac{80 - d}{80}$ for $0 < d < 80$ ($1$ at $d \le 0$, $0$ at $d \ge 80$) |
| **Medium** | Symmetric triangle | $(20, 80, 140)\text{ cm}$ | $\frac{d - 20}{60}$ for $20 < d \le 80$; $\frac{140 - d}{60}$ for $80 < d < 140$; $0$ otherwise |
| **Far** | Right-shoulder triangle | $(80, 140, 140)\text{ cm}$ | $\frac{d - 80}{60}$ for $80 < d < 140$; $1$ for $d \ge 140$; $0$ for $d \le 80$ |

Earlier in our work we tested narrower triangles (`Near (0,0,60)`, `Medium (40,100,160)`, `Far (140,200,200)`), but noticed that between `60 cm` and `140 cm` only `Medium` was active, which caused the weighted average to collapse to a flat constant speed across an `80 cm` stretch. Expanding the overlap so each triangle's base meets the adjacent triangle's peak (`20–80 cm` and `80–140 cm`) removed all flat plateaus so wheel speed drops smoothly across the entire approach.

![Triangular Membership Functions](../images/membership_functions.png)

*Figure 2: Input triangular membership functions for obstacle distance showing overlap regions and worked examples.*

### 4.2 Fuzzy Rules and Output Speeds

Following the weighted-average structure covered in Lecture 5, we defined three fuzzy rules plus a mandatory safety stop at `d <= 20 cm`:

| Rule | Antecedent (IF) | Consequent (THEN) | Speed Singleton | 8-bit PWM | PCA9685 12-bit |
|---|---|---|---|---:|---:|
| **Safety** | Distance $d \le 20\text{ cm}$ | **Stop** and evade | $0\%$ | `0` | `0` |
| **Rule 1** | Distance is **Near** | Motor speed is **Slow** | $30\%$ | `77` | `966` |
| **Rule 2** | Distance is **Medium** | Motor speed is **Medium** | $60\%$ | `153` | `1920` |
| **Rule 3** | Distance is **Far** | Motor speed is **Fast** | $100\%$ | `255` | `3200` |

We set `Slow = 30%` rather than `20%` because our four 1:48 TT gearmotors stalled on floor friction below ~25% duty cycle.

### 4.3 Weighted Average Defuzzification and PWM Scaling

For any distance $d > 20\text{ cm}$, the crisp output speed percentage is calculated as:

$$v_{\text{out}} = \frac{\mu_{\text{Near}} \cdot 30 + \mu_{\text{Medium}} \cdot 60 + \mu_{\text{Far}} \cdot 100}{\mu_{\text{Near}} + \mu_{\text{Medium}} + \mu_{\text{Far}}}$$

This percentage is converted to an 8-bit PWM value and then to the KS0489 12-bit PCA9685 count:

$$\text{PWM}_8 = \left\lfloor \frac{v_{\text{out}}}{100} \times 255 + 0.5 \right\rfloor, \qquad \text{PCA}_{12} = \left\lfloor \frac{\text{PWM}_8 \times 3200}{255} \right\rfloor$$

### 4.4 Worked Hand Calculations

**Example 1: Obstacle at $d = 50\text{ cm}$ (Near–Medium overlap)**
1. Fuzzification:
   - $\mu_{\text{Near}}(50) = \frac{80 - 50}{80} = \frac{30}{80} = 0.375$
   - $\mu_{\text{Medium}}(50) = \frac{50 - 20}{60} = \frac{30}{60} = 0.500$
   - $\mu_{\text{Far}}(50) = 0$
2. Active Rules: **Rule 1** (`Near → 30%`) and **Rule 2** (`Medium → 60%`).
3. Defuzzification:
   $$v_{\text{out}} = \frac{(0.375 \times 30) + (0.500 \times 60)}{0.375 + 0.500} = \frac{11.25 + 30.00}{0.875} = \mathbf{47.14\%}$$
4. Motor PWM:
   - $\text{PWM}_8 = \lfloor 0.4714 \times 255 + 0.5 \rfloor = \mathbf{120}$
   - $\text{PCA}_{12} = \lfloor (120 \times 3200) / 255 \rfloor = \mathbf{1505}$

**Example 2: Obstacle at $d = 110\text{ cm}$ (Medium–Far overlap)**
1. Fuzzification:
   - $\mu_{\text{Near}}(110) = 0$
   - $\mu_{\text{Medium}}(110) = \frac{140 - 110}{60} = 0.500$
   - $\mu_{\text{Far}}(110) = \frac{110 - 80}{60} = 0.500$
2. Active Rules: **Rule 2** (`Medium → 60%`) and **Rule 3** (`Far → 100%`).
3. Defuzzification:
   $$v_{\text{out}} = \frac{(0.500 \times 60) + (0.500 \times 100)}{0.500 + 0.500} = \frac{80.0}{1.0} = \mathbf{80.0\%}$$
4. Motor PWM:
   - $\text{PWM}_8 = \lfloor 0.80 \times 255 + 0.5 \rfloor = \mathbf{204}$
   - $\text{PCA}_{12} = \lfloor (204 \times 3200) / 255 \rfloor = \mathbf{2560}$

![Control Surface](../images/flc_speed_response_curve.png)

*Figure 3: Fuzzy logic output speed vs. obstacle distance compared to a crisp bang-bang step at 20 cm.*

---

## 5. Embedded Implementation

The fuzzy controller is implemented in `firmware/include/FuzzyLogicController.h` and included directly by the main sketch `firmware/keyes_robot_bluetooth_fuzzy/keyes_robot_bluetooth_fuzzy.ino`.

Key parts of the firmware:
1. **Standalone Autonomous Boot Default (Bluetooth Disabled):** The robot boots directly into `MODE_AUTONOMOUS` after the 2-second hold with `<SoftwareSerial.h>` and manual Bluetooth code removed, reducing SRAM footprint to `558 bytes (27%)` and keeping hardware interrupts clean for ultrasonic timing.
2. **Mirrored 4WD Motor Polarity Compensation:** Because the left (`M1/M2`, `CH0–CH3`) and right (`M3/M4`, `CH4–CH7`) TT gearmotors are mounted 180° opposite on the chassis, sending identical direction bits caused the robot to spin left in place. Per-channel invert flags (`INVERT_M1_CH0 = true`, `INVERT_M2_CH2 = true`, `INVERT_M3_CH4 = false`, `INVERT_M4_CH6 = false`) align all four wheels forward, and a `'W'` command tests each wheel sequentially.
3. **Ultrasonic Noise Filtering & Dropout Safety:** The HC-SR04 is triggered every `65 ms` (exceeding its `60 ms` echo settling requirement) with automatic stuck-HIGH `ECHO` recovery, a `30 ms` `pulseIn()` timeout, a 3-sample median filter (`median3`), and 3-timeout dropout protection (holding the last valid distance across isolated missed pings). Echoes below `2 cm` clamp to `2.0 cm` so obstacles pressed against the sensor always trigger a stop.
4. **Slow-and-Stop Default with Optional Non-Blocking Evade (`'E'`):** By default (`evadeEnabled = false`), the robot smoothly slows from `140 cm` to `21 cm` and halts cleanly at `d <= 20 cm` until the path clears. Sending `'E'` toggles a non-blocking evasive maneuver: full stop (`800 ms`), reverse (`320 ms` at `60%`), pivot right (`360 ms`), and fresh re-measurement.
5. **Live Fuzzy Inference Telemetry (4 Hz):** Every `250 ms` over `9600 baud` USB serial, the Arduino outputs the current distance, membership values, fired rules, defuzzified speed, and PWM counts:
   ```text
   d= 50.0cm | MF[N=0.38 M=0.50 F=0.00] | Rules[R1(Near->30%) + R2(Med->60%)] | Out: 47.1% PWM8=120 PCA12=1505 | AUTO_FUZZY
   ```
   Sending `'P'` pauses the motors while keeping the live sensor trace running (useful for bench verification), `'W'` tests each wheel one by one, `'K'` reports I²C `PCA9685` + `HC-SR04` status, and `'Z'` prints a 12-point verification table computed directly on the ATmega328P (verified live on `/dev/ttyUSB0`: `15/15` rows matching Python with `0` mismatches).

---

## 6. Expected Outputs and Verification Results

We cross-checked the C++ `FuzzyLogicController.h` header against the Python reference model (`simulation/fuzzy_controller.py`) using `simulation/verify_parity.py`. All 27 test distances matched to exact `PWM8` and `PCA12` values, and speed increased strictly at every centimeter from `21 cm` to `140 cm`.

| Distance (cm) | $\mu_{\text{Near}}$ | $\mu_{\text{Med}}$ | $\mu_{\text{Far}}$ | Fired Rules | Speed (%) | PWM8 | PCA12 | Robot Behavior |
|---:|---:|---:|---:|---|---:|---:|---:|---|
| 10.0 | 0.875 | 0.000 | 0.000 | `SAFETY_STOP (d<=20cm)` | 0.0% | 0 | 0 | Stop, reverse, and pivot right |
| 20.0 | 0.750 | 0.000 | 0.000 | `SAFETY_STOP (d<=20cm)` | 0.0% | 0 | 0 | Stop, reverse, and pivot right |
| 25.0 | 0.688 | 0.083 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 33.2% | 85 | 1066 | Slow creep near obstacle |
| 35.0 | 0.562 | 0.250 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 39.2% | 100 | 1254 | Smooth low-speed approach |
| 50.0 | 0.375 | 0.500 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 47.1% | 120 | 1505 | Worked Example 1 (blended) |
| 65.0 | 0.188 | 0.750 | 0.000 | `R1(Near->30%) + R2(Med->60%)` | 54.0% | 138 | 1731 | Decelerating toward slow zone |
| 80.0 | 0.000 | 1.000 | 0.000 | `R2(Med->60%)` | 60.0% | 153 | 1920 | Medium cruising speed |
| 95.0 | 0.000 | 0.750 | 0.250 | `R2(Med->60%) + R3(Far->100%)` | 70.0% | 179 | 2246 | Slowing from fast cruise |
| 110.0 | 0.000 | 0.500 | 0.500 | `R2(Med->60%) + R3(Far->100%)` | 80.0% | 204 | 2560 | Worked Example 2 (blended) |
| 125.0 | 0.000 | 0.250 | 0.750 | `R2(Med->60%) + R3(Far->100%)` | 90.0% | 230 | 2886 | High-speed approach |
| 140.0 | 0.000 | 0.000 | 1.000 | `R3(Far->100%)` | 100.0% | 255 | 3200 | Full cruising speed |
| 200.0 | 0.000 | 0.000 | 1.000 | `R3(Far->100%)` | 100.0% | 255 | 3200 | Full cruising speed (max range) |

---

## 7. Practical Observations and Limitations

During laboratory floor trials at Kirinyaga University, we observed several real-world behaviors that shaped our final firmware:

1. **Flat vs. Narrow Obstacles:** When approaching a flat wooden board or a person's shoe, the HC-SR04 returned steady readings, allowing the robot to decelerate smoothly and stop reliably around `20 cm` before reversing and turning. When approaching thin cylindrical steel stool legs, ultrasonic waves occasionally scattered away from the receiver until the wider wooden top entered the sensor's ~15° beam.
2. **Echo Interference and Median Filtering:** Sampling faster than `60 ms` caused occasional false short readings from late reflections. Enforcing a `65 ms` ping interval and a 3-sample rolling median eliminated erratic twitching while keeping braking responsive.
3. **Motor Stall Floor:** At PWM values below ~25%, the 4WD chassis could hum without moving on rough joints in the terrazzo floor. Setting the `Slow` consequent to `30%` (`PWM8 = 77`, `PCA12 = 966`) kept low-speed motion smooth and consistent.
4. **Future Improvements:** Mounting the HC-SR04 on a scanning micro-servo (or adding left/right side ultrasonic or IR sensors) would allow the robot to inspect left and right clearance and use a two-input fuzzy controller for steering direction in addition to speed.

---

## 8. Conclusion

We designed, verified, and implemented a triangular fuzzy logic speed controller on our Keyestudio KS0489 4WD Arduino robot. By overlapping the `Near (0, 0, 80)`, `Medium (20, 80, 140)`, and `Far (80, 140, 140)` triangular membership functions across the full deceleration band and combining them with weighted-average defuzzification (`30% / 60% / 100%`) and a `20 cm` safety stop, the robot slows down smoothly instead of braking abruptly. The GitHub firmware, Python simulation, verification suite, and live serial telemetry all share the exact same fuzzy parameters and match our calculations across all tested distances.

---

## 9. References

1. Zadeh, L. A. (1965). Fuzzy sets. *Information and Control*, 8(3), 338–353.
2. Ross, T. J. (2010). *Fuzzy Logic with Engineering Applications* (3rd ed.). Wiley.
3. EEE 2420 Lecture 5 Notes: *Fuzzy Logic and Triangular/Trapezoidal Membership Functions*, Kirinyaga University.
4. Keyestudio KS0489 4WD Mechanical Arm Smart Car Shield Documentation (PCA9685 + TB6612FNG).
