# System Architecture and Block Diagram

## 1. Closed-Loop Block Diagram

```mermaid
flowchart LR
    US["HC-SR04 Ultrasonic Sensor<br/>(TRIG=D12, ECHO=D13)<br/>65 ms ping + 3-sample median"] -->|"Filtered Distance d<br/>[0, 200] cm"| FZ["Fuzzifier<br/>Triangular MFs<br/>Near / Med / Far"]
    FZ -->|"μ_Near, μ_Med, μ_Far"| RB["Rule Base<br/>R1: Near→30%<br/>R2: Med→60%<br/>R3: Far→100%"]
    RB -->|"Rule Weights<br/>w1, w2, w3"| DF["Defuzzifier<br/>Weighted Average<br/>v_out → PWM8 → PCA12"]
    DF -->|"I2C (0x47)<br/>A4/A5"| MD["Keyestudio KS0489 Shield<br/>PCA9685 12-bit PWM +<br/>Dual TB6612FNG"]
    MD -->|"CH0–CH7<br/>(capped 3200/4095)"| MT["4x TT DC Gearmotors<br/>(4WD Chassis)"]
    MT -.->|"Robot Motion"| ENV["Obstacle / Lab Floor"]
    ENV -.->|"40 kHz Echo"| US
    DF -.->|"9600 baud USB Serial"| TEL["Live Fuzzy Telemetry<br/>(d, MFs, Rules, Speed%, PWM)"]
```

---

## 2. Architectural Diagram

![System Block Diagram](../images/system_block_diagram.png)

---

## 3. Six-Stage Control Pipeline

Every `65 ms`, the Arduino Uno R3 executes the following closed-loop pipeline:

### Stage 1: Ultrasonic Distance Sensing and Median Filtering
- A 10 µs trigger pulse on `D12` emits a 40 kHz acoustic burst from the HC-SR04 (with automatic stuck-HIGH `ECHO` recovery for HC-SR04 clone boards).
- `pulseIn(D13, HIGH, 30000)` measures the echo return time $T$ in microseconds, and distance is computed as:
  $$d_{\text{raw}} = \frac{T \times 0.0343}{2}$$
- A 65 ms sampling interval satisfies the HC-SR04's 60 ms echo settling requirement. Three consecutive samples pass through `median3()` to reject isolated noise spikes.
- Dropout protection requires 3 consecutive timeouts (`duration == 0`) before declaring the path clear ($d = 200\text{ cm}$), holding the last valid reading during isolated missed echoes so the robot never surges into obstacles. If an object is right against the sensor ($d < 2\text{ cm}$), the reading is clamped to $2.0\text{ cm}$ so the safety stop triggers reliably.

### Stage 2: Safety Threshold Check ($d \le 20\text{ cm}$)
- Whenever the filtered distance drops to $20.0\text{ cm}$ or less, the fuzzy output is overridden to $0\%$ (`PWM8 = 0`, `PCA12 = 0`).
- By default (`evadeEnabled = false`), the robot executes a clean **Slow-and-Stop & Hold** until the obstacle clears. Toggling `'E'` over serial enables the non-blocking evasive state machine: full stop (`800 ms`), reverse (`320 ms` at `60%`), pivot right (`360 ms`), and fresh ultrasonic re-check before resuming forward motion.

### Stage 3: Fuzzification (Triangular Membership Functions)
Over the universe $U = [0, 200]\text{ cm}$, the crisp distance $d$ is evaluated against three overlapping triangular sets:
- **Near** $(0, 0, 80)\text{ cm}$: $\mu_{\text{Near}}(d) = \max(0, \min(1, (80 - d)/80))$
- **Medium** $(20, 80, 140)\text{ cm}$: $\mu_{\text{Medium}}(d) = \max\left(0, \min\left(\frac{d - 20}{60}, \frac{140 - d}{60}\right)\right)$
- **Far** $(80, 140, 140)\text{ cm}$: $\mu_{\text{Far}}(d) = \max(0, \min(1, (d - 80)/60))$

Because `Near` overlaps `Medium` across `(20, 80) cm` and `Medium` overlaps `Far` across `(80, 140) cm`, there are no flat speed plateaus anywhere in the active deceleration range.

### Stage 4: Rule Evaluation
1. **R1:** IF Distance is **Near**, THEN Speed is **Slow** ($30\%$).
2. **R2:** IF Distance is **Medium**, THEN Speed is **Medium** ($60\%$).
3. **R3:** IF Distance is **Far**, THEN Speed is **Fast** ($100\%$).

### Stage 5: Weighted Average Defuzzification
$$v_{\text{out}} = \frac{\mu_{\text{Near}} \cdot 30 + \mu_{\text{Medium}} \cdot 60 + \mu_{\text{Far}} \cdot 100}{\mu_{\text{Near}} + \mu_{\text{Medium}} + \mu_{\text{Far}}}$$

### Stage 6: Actuation and Live Telemetry
- $v_{\text{out}}$ is converted to 8-bit PWM (`0–255`) using half-up rounding and scaled to 12-bit PCA9685 counts (`0–3200`).
- The Arduino writes direction and PWM registers over I2C (`0x47`) to the PCA9685, which drives the dual TB6612FNG H-bridges for all four wheels (`M1–M4`).
- At 4 Hz, the firmware prints `d`, `MF[N, M, F]`, fired rules, `Out %`, `PWM8`, `PCA12`, and current state over 9600-baud serial.
