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

