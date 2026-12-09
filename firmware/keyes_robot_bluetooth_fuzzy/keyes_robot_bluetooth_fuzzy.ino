/**
 * =========================================================================================
 * Keyestudio 4WD Robot Arm Car (KS0489 PCA9685+TB6612 Shield) — Bluetooth + Fuzzy Logic FLC
 * Platform: Arduino Uno R3 + Keyestudio KS0489 4WD TB6612 Shield (PCA9685 @ I2C 0x47)
 *           (Also auto-falls back to direct TB6612 digital pins D4/D5/D2/D6 if no PCA9685)
 * Sensor:   HC-SR04 Ultrasonic Distance Sensor (TRIG = D12, ECHO = D13)
 * Wireless: Keyes / Keyestudio Bluetooth (HC-05 / HC-06 / HM-10 / DX-BT24 @ 9600 baud)
 * Course:   Artificial Intelligence and Logic
 *
 * KS0489 Hardware Architecture (Auto-Detected at Boot via I2C):
 *   - PCA9685 16-ch 12-bit PWM Driver @ I2C 0x47 (A4=SDA, A5=SCL) -> Dual TB6612FNG
 *       M1 (Left Front):  CH0 = Direction (4095=Fwd, 0=Rev), CH1 = Speed (0..3200)
 *       M2 (Left Rear):   CH2 = Direction (4095=Fwd, 0=Rev), CH3 = Speed (0..3200)
 *       M3 (Right Front): CH4 = Direction (4095=Fwd, 0=Rev), CH5 = Speed (0..3200)
 *       M4 (Right Rear):  CH6 = Direction (4095=Fwd, 0=Rev), CH7 = Speed (0..3200)
 *   - Ultrasonic HC-SR04: TRIG = D12, ECHO = D13 (>= 65 ms ping interval + 3-sample median)
 *   - Keyes Bluetooth (9600 baud):
 *       Primary:  Hardware Serial D0 (RX) / D1 (TX) — Shield BT slot
 *       Fallback: SoftwareSerial D3 (RX, INPUT_PULLUP) / D11 (TX)
 *
 * Mobile Bluetooth App Commands (9600 baud):
 *   'F' / 'f' / 'U' / '1' : Forward (Fuzzy speed regulation + 20 cm obstacle auto-brake)
 *   'B' / 'b' / 'D' / '2' : Backward (Always allowed to back away from obstacles)
 *   'L' / 'l' / '3'       : Spin Left
 *   'R' / 'r' / '4'       : Spin Right
 *   'G' / 'g'             : Forward-Left curve (with 20 cm auto-brake)
 *   'I' / 'i'             : Forward-Right curve (with 20 cm auto-brake)
 *   'H' / 'h'             : Backward-Left curve
 *   'J' / 'j'             : Backward-Right curve
 *   'S' / 's' / '0'       : Stop (also exits Autonomous mode back to Manual)
 *   'A' / 'a' / 'X' / 'Y' : Autonomous Fuzzy Logic Obstacle Avoidance Mode
 *   'M' / 'm'             : Manual Bluetooth Remote Control Mode
 *   'T' / 't' / '?'       : Full Fuzzy Logic & Sensor Telemetry
 *   'K' / 'k'             : Hardware Diagnostic Report (I2C PCA9685 + HC-SR04 raw/median)
 *   'V' / 'v'             : Toggle periodic 1 Hz compact telemetry (ON by default)
 * =========================================================================================
 */

#include <Wire.h>
#include <SoftwareSerial.h>

// =========================================================================================
// ZERO-DEPENDENCY PCA9685 I2C DRIVER (KS0489 default = 0x47, fallback = 0x40)
// =========================================================================================
#define PCA9685_MODE1      0x00
#define PCA9685_PRESCALE   0xFE
#define PCA9685_LED0_ON_L  0x06

uint8_t pcaAddr     = 0;      // 0 = not detected, 0x47 = KS0489, 0x40 = generic
bool    usePCA9685  = false;
// Cap 12-bit PWM to 3200/4095 (~78%) to protect 6V TT motors on 7.4V-8.4V 2S Li-ion packs
const uint16_t PCA_MAX_MOTOR_PWM = 3200;

void pcaWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(pcaAddr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t pcaReadReg(uint8_t reg) {
  Wire.beginTransmission(pcaAddr);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(pcaAddr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}

bool pcaProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void pcaInit(uint8_t addr, float freqHz) {
  pcaAddr = addr;
  pcaWriteReg(PCA9685_MODE1, 0x00); // Normal mode
  delay(5);

  uint8_t oldmode = pcaReadReg(PCA9685_MODE1);
  uint8_t sleepmode = (oldmode & 0x7F) | 0x10; // Sleep to set prescale
  pcaWriteReg(PCA9685_MODE1, sleepmode);

  // prescale = round(25MHz / (4096 * freq)) - 1
  float prescaleval = (25000000.0f / (4096.0f * freqHz)) - 1.0f;
  uint8_t prescale = (uint8_t)floor(prescaleval + 0.5f);
  pcaWriteReg(PCA9685_PRESCALE, prescale);

  pcaWriteReg(PCA9685_MODE1, oldmode);
  delay(5);
  pcaWriteReg(PCA9685_MODE1, oldmode | 0xA1); // Auto-increment + restart
}

void pcaSetPWM(uint8_t ch, uint16_t onVal, uint16_t offVal) {
  if (!usePCA9685) return;
  Wire.beginTransmission(pcaAddr);
  Wire.write(PCA9685_LED0_ON_L + 4 * ch);
  Wire.write(onVal & 0xFF);
  Wire.write((onVal >> 8) & 0x0F);
  Wire.write(offVal & 0xFF);
  Wire.write((offVal >> 8) & 0x0F);
  Wire.endTransmission();
}

void pcaSetPinFull(uint8_t ch, bool high) {
  if (high) {
    pcaSetPWM(ch, 0, 4095);
  } else {
    pcaSetPWM(ch, 0, 0);
  }
}

// =========================================================================================
// DIRECT PIN FALLBACK (Non-PCA9685 Keyestudio TB6612 Shield)
// =========================================================================================
const int ML_CTRL = 4;
const int ML_PWM  = 5;
const int MR_CTRL = 2;
const int MR_PWM  = 6;

// HC-SR04 Ultrasonic Sensor Pins
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// SoftwareSerial Fallback (Pins 3=RX, 11=TX) — only writes back if traffic seen on softBT
SoftwareSerial softBT(3, 11);
bool softBTActive = false;

// Fuzzy Distance Universe & Safety Threshold
const float STOP_DISTANCE_CM = 20.0f;   // Mandatory safety stop at <= 20 cm
const float MAX_DISTANCE_CM  = 200.0f;  // 2-meter sensing universe

// Non-blocking Timers (>= 65 ms strictly satisfies HC-SR04 60 ms echo settling spec)
const unsigned long PING_INTERVAL_MS      = 65;
const unsigned long TELEMETRY_INTERVAL_MS = 1000;
unsigned long lastPingTime      = 0;
unsigned long lastTelemetryTime = 0;

// HC-SR04 Raw & 3-Sample Rolling Median Filter
float         distWindow[3]     = {200.0f, 200.0f, 200.0f};
int           distIdx           = 0;
unsigned long lastRawEchoUs     = 0;
float         lastRawDistCm     = 200.0f;
float         currentDistanceCm = 200.0f;

// Fuzzy Inference State
float lastMuNear       = 0.0f;
float lastMuMedium     = 0.0f;
float lastMuFar        = 1.0f;
float lastSpeedPercent = 100.0f;
int   lastFuzzyPwm     = 255;

// Operational Modes & Control State
enum RobotMode { MODE_MANUAL, MODE_AUTONOMOUS };
RobotMode currentMode   = MODE_MANUAL;
char      activeCommand = 'S';
bool      telemetryOn   = true;
bool      brakeAlerted  = false;

// Autonomous Evasion State Machine
// 0 = Fuzzy forward, 1 = Pause (120ms), 2 = Reverse (300ms), 3 = Spin right (350ms)
unsigned long autoActionStart = 0;
int autoState = 0;

// =========================================================================================
// FUZZY LOGIC CONTROLLER (Triangular Membership Functions + Weighted-Average Defuzzification)
// =========================================================================================

float trimf(float x, float a, float b, float c) {
  if (x <= a || x >= c) return 0.0f;
  if (x == b) return 1.0f;
  if (x > a && x < b) return (x - a) / (b - a);
  return (c - x) / (c - b);
}

float trimfLeft(float x, float b, float c) {
  if (x <= b) return 1.0f;
  if (x >= c) return 0.0f;
  return (c - x) / (c - b);
}

float trimfRight(float x, float a, float b) {
  if (x <= a) return 0.0f;
  if (x >= b) return 1.0f;
  return (x - a) / (b - a);
}

int computeFuzzySpeed(float distCm) {
  float d = constrain(distCm, 0.0f, MAX_DISTANCE_CM);

  // 1. Fuzzification: Near(0,0,60), Medium(40,100,160), Far(140,200,200)
  lastMuNear   = trimfLeft(d, 0.0f, 60.0f);
  lastMuMedium = trimf(d, 40.0f, 100.0f, 160.0f);
  lastMuFar    = trimfRight(d, 140.0f, 200.0f);

  // Mandatory safety stop at <= 20 cm
  if (distCm <= STOP_DISTANCE_CM) {
    lastSpeedPercent = 0.0f;
    lastFuzzyPwm     = 0;
    return 0;
  }

  // 2. Defuzzification (Weighted Average)
  // Consequents: Slow=30% (above 4WD gearbox stall floor), Medium=65%, Fast=100%
  float num = (lastMuNear * 30.0f) + (lastMuMedium * 65.0f) + (lastMuFar * 100.0f);
  float den = lastMuNear + lastMuMedium + lastMuFar;
  lastSpeedPercent = (den > 0.0001f) ? (num / den) : 0.0f;

  lastFuzzyPwm = constrain((int)round((lastSpeedPercent / 100.0f) * 255.0f), 0, 255);
  return lastFuzzyPwm;
}

// =========================================================================================
// HC-SR04 ULTRASONIC SENSOR ACQUISITION (TRIG=12, ECHO=13)
// =========================================================================================

float measureDistanceRaw() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000); // 25 ms timeout (~4.2 m)
  lastRawEchoUs = duration;

  if (duration == 0 || duration < 80) {
    lastRawDistCm = MAX_DISTANCE_CM;
    return MAX_DISTANCE_CM;
  }

  float dist = (duration * 0.0343f) / 2.0f;
  if (dist < 2.0f || dist > MAX_DISTANCE_CM) {
    lastRawDistCm = MAX_DISTANCE_CM;
    return MAX_DISTANCE_CM;
  }
  lastRawDistCm = dist;
  return dist;
}

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

float updateFilteredDistance() {
  distWindow[distIdx] = measureDistanceRaw();
  distIdx = (distIdx + 1) % 3;
  currentDistanceCm = median3(distWindow[0], distWindow[1], distWindow[2]);
  return currentDistanceCm;
}

// =========================================================================================
// DUAL MOTOR DRIVER: KS0489 PCA9685 (I2C 0x47) + DIRECT TB6612 FALLBACK
// =========================================================================================

void driveMotors(bool leftFwd, int leftPwm8, bool rightFwd, int rightPwm8) {
  leftPwm8  = constrain(leftPwm8,  0, 255);
  rightPwm8 = constrain(rightPwm8, 0, 255);

  if (usePCA9685) {
    uint16_t left12  = (uint16_t)map(leftPwm8,  0, 255, 0, PCA_MAX_MOTOR_PWM);
    uint16_t right12 = (uint16_t)map(rightPwm8, 0, 255, 0, PCA_MAX_MOTOR_PWM);

    // KS0489 Official Mapping:
    // M1 (ch0=DIR, ch1=PWM) & M2 (ch2=DIR, ch3=PWM) = Left side
    // M3 (ch4=DIR, ch5=PWM) & M4 (ch6=DIR, ch7=PWM) = Right side
    pcaSetPinFull(0, leftFwd);  pcaSetPWM(1, 0, left12);
    pcaSetPinFull(2, leftFwd);  pcaSetPWM(3, 0, left12);
    pcaSetPinFull(4, rightFwd); pcaSetPWM(5, 0, right12);
    pcaSetPinFull(6, rightFwd); pcaSetPWM(7, 0, right12);
  } else {
    digitalWrite(ML_CTRL, leftFwd  ? HIGH : LOW);
    analogWrite(ML_PWM, leftPwm8);
    digitalWrite(MR_CTRL, rightFwd ? HIGH : LOW);
    analogWrite(MR_PWM, rightPwm8);
  }
}

void car_front(int speed) { driveMotors(true,  speed, true,  speed); }
void car_back(int speed)  { driveMotors(false, speed, false, speed); }
void car_left(int speed)  { driveMotors(false, speed, true,  speed); }
void car_right(int speed) { driveMotors(true,  speed, false, speed); }

void car_stop() {
  if (usePCA9685) {
    for (uint8_t ch = 0; ch < 8; ch++) {
      pcaSetPWM(ch, 0, 0);
    }
  } else {
    digitalWrite(ML_CTRL, LOW);
    analogWrite(ML_PWM, 0);
    digitalWrite(MR_CTRL, LOW);
    analogWrite(MR_PWM, 0);
  }
}

// =========================================================================================
// BLUETOOTH & SERIAL COMMUNICATION
// =========================================================================================

void sendReply(const char* msg) {
  Serial.println(msg);
  // Only transmit on SoftwareSerial if an external BT module actually sent bytes on Pin 3
  // (avoids unnecessary interrupt blocking during HC-SR04 pulseIn!)
  if (softBTActive) {
    softBT.println(msg);
  }
}

// Compact telemetry (<= 20 bytes — BLE HM-10 / DX-BT24 single-MTU safe)
void sendCompactTelemetry() {
  char buf[24];
  snprintf(buf, sizeof(buf), "D:%dcm P:%d %c",
           (int)round(currentDistanceCm),
           lastFuzzyPwm,
           (currentMode == MODE_AUTONOMOUS) ? 'A' : activeCommand);
  sendReply(buf);
}

// Full Fuzzy Logic telemetry ('T' or '?')
void sendFullTelemetry() {
  char buf[120];
  int dInt   = (int)currentDistanceCm;
  int dDec   = (int)((currentDistanceCm - dInt) * 10.0f);
  int nPct   = (int)(lastMuNear * 100.0f);
  int mPct   = (int)(lastMuMedium * 100.0f);
  int fPct   = (int)(lastMuFar * 100.0f);
  int spdInt = (int)round(lastSpeedPercent);

  snprintf(buf, sizeof(buf),
           "DIST:%d.%dcm | MU(N:%d%% M:%d%% F:%d%%) | SPD:%d%% PWM:%d | MODE:%s CMD:%c",
           dInt, dDec, nPct, mPct, fPct, spdInt, lastFuzzyPwm,
           (currentMode == MODE_AUTONOMOUS) ? "AUTO" : "MANUAL",
           activeCommand);
  sendReply(buf);
}

// Hardware diagnostic report ('D')
void sendDiagnosticReport() {
  char buf[120];
  sendReply("=== KS0489 HARDWARE DIAGNOSTIC ===");
  if (usePCA9685) {
    snprintf(buf, sizeof(buf), "DRIVER: PCA9685 FOUND @ I2C 0x%02X (4WD CH0-7)", pcaAddr);
  } else {
    snprintf(buf, sizeof(buf), "DRIVER: NO I2C PCA9685 -> DIRECT TB6612 (D4/5, D2/6)");
  }
  sendReply(buf);

  // Scan full I2C bus
  int foundCount = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (pcaProbe(a)) {
      snprintf(buf, sizeof(buf), "I2C_DEV: 0x%02X", a);
      sendReply(buf);
      foundCount++;
    }
  }
  if (foundCount == 0) {
    sendReply("I2C_DEV: NONE (check shield seating & power)");
  }

  int rawInt = (int)lastRawDistCm;
  int medInt = (int)currentDistanceCm;
  snprintf(buf, sizeof(buf), "HCSR04(D12/D13): rawEcho=%luus raw=%dcm median=%dcm",
           lastRawEchoUs, rawInt, medInt);
  sendReply(buf);
  sendFullTelemetry();
}

void processCommand(char cmd) {
  if (cmd == '\r' || cmd == '\n' || cmd == ' ') return;

  switch (cmd) {
    case 'A': case 'a': case 'X': case 'x': case 'Y': case 'y':
      currentMode  = MODE_AUTONOMOUS;
      autoState    = 0;
      brakeAlerted = false;
      sendReply("MODE:AUTO");
      break;

    case 'M': case 'm':
      currentMode   = MODE_MANUAL;
      activeCommand = 'S';
      brakeAlerted  = false;
      car_stop();
      sendReply("MODE:MANUAL");
      break;

    case 'T': case 't': case '?':
      sendFullTelemetry();
      break;

    case 'K': case 'k':
      sendDiagnosticReport();
      break;

    case 'V': case 'v':
      telemetryOn = !telemetryOn;
      sendReply(telemetryOn ? "TEL:ON" : "TEL:OFF");
      break;

    case 'F': case 'f': case 'U': case 'u': case '1':
    case 'B': case 'b': case 'D': case 'd': case '2':
    case 'L': case 'l': case '3':
    case 'R': case 'r': case '4':
    case 'G': case 'g':
    case 'I': case 'i':
    case 'H': case 'h':
    case 'J': case 'j':
    case 'S': case 's': case '0':
      if (cmd == 'S' || cmd == 's' || cmd == '0') {
        currentMode   = MODE_MANUAL;
        activeCommand = 'S';
        brakeAlerted  = false;
        car_stop();
        sendReply("CMD:S");
      } else {
        currentMode   = MODE_MANUAL;
        activeCommand = cmd;
        if (cmd != 'F' && cmd != 'f' && cmd != 'U' && cmd != 'u' && cmd != '1' &&
            cmd != 'G' && cmd != 'g' && cmd != 'I' && cmd != 'i') {
          brakeAlerted = false;
        }
        char echoBuf[20];
        snprintf(echoBuf, sizeof(echoBuf), "CMD:%c P:%d", cmd, lastFuzzyPwm);
        sendReply(echoBuf);
      }
      break;

    default:
      break;
  }
}

// =========================================================================================
// SETUP
// =========================================================================================

void setup() {
  // Keyes Bluetooth & USB Serial @ 9600 baud
  Serial.begin(9600);
  softBT.begin(9600);
  pinMode(3, INPUT_PULLUP);

  // Configure Ultrasonic Pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Soft-start delay for battery & shield power rail stabilization
  delay(350);

  // Initialize I2C & Auto-Detect KS0489 PCA9685 (0x47, fallback 0x40)
  Wire.begin();
  Wire.setClock(100000);
  if (pcaProbe(0x47)) {
    usePCA9685 = true;
    pcaInit(0x47, 60.0f);
  } else if (pcaProbe(0x40)) {
    usePCA9685 = true;
    pcaInit(0x40, 60.0f);
  } else {
    usePCA9685 = false;
    pinMode(ML_CTRL, OUTPUT);
    pinMode(ML_PWM, OUTPUT);
    pinMode(MR_CTRL, OUTPUT);
    pinMode(MR_PWM, OUTPUT);
  }
  car_stop();

  // Prime 3-sample median filter with HC-SR04-safe 65 ms spacing
  for (int i = 0; i < 3; i++) {
    updateFilteredDistance();
    delay(65);
  }
  computeFuzzySpeed(currentDistanceCm);

  sendReply(usePCA9685 ? "KS0489 PCA9685+BT OK" : "KS0523 DIRECT+BT OK");
  sendDiagnosticReport();
}

// =========================================================================================
// MAIN LOOP
// =========================================================================================

void loop() {
  // 1. Poll Hardware Serial (Shield BT header + USB) and SoftwareSerial fallback
  while (Serial.available() > 0) {
    processCommand((char)Serial.read());
  }
  while (softBT.available() > 0) {
    softBTActive = true;
    processCommand((char)softBT.read());
  }

  // 2. Non-blocking HC-SR04 Ultrasonic Sampling (every 65 ms)
  unsigned long now = millis();
  if (now - lastPingTime >= PING_INTERVAL_MS) {
    lastPingTime = now;
    updateFilteredDistance();
  }

  // 3. Compute Fuzzy-Regulated Speed
  int fuzzyPwm = computeFuzzySpeed(currentDistanceCm);

  // 4. Execute Autonomous or Manual Navigation
  if (currentMode == MODE_AUTONOMOUS) {
    if (currentDistanceCm <= STOP_DISTANCE_CM && autoState == 0) {
      autoState       = 1;
      autoActionStart = now;
      car_stop();
      sendReply("AUTO:EVADE");
    }

    if (autoState == 1) {
      car_stop();
      if (now - autoActionStart >= 120) {
        autoState       = 2;
        autoActionStart = now;
      }
    } else if (autoState == 2) {
      car_back(165);
      if (now - autoActionStart >= 300) {
        autoState       = 3;
        autoActionStart = now;
      }
    } else if (autoState == 3) {
      car_right(185);
      if (now - autoActionStart >= 350) {
        autoState = 0;
        car_stop();
      }
    } else {
      car_front(fuzzyPwm);
    }

  } else {
    bool obstacleAhead = (currentDistanceCm <= STOP_DISTANCE_CM);
    if (!obstacleAhead) {
      brakeAlerted = false;
    }

    switch (activeCommand) {
      case 'F': case 'f': case 'U': case 'u': case '1':
        if (obstacleAhead) {
          car_stop();
          if (!brakeAlerted) {
            brakeAlerted = true;
            sendReply("BRAKE:<=20cm");
          }
        } else {
          car_front(fuzzyPwm);
        }
        break;

      case 'B': case 'b': case 'D': case 'd': case '2':
        car_back(190);
        break;

      case 'L': case 'l': case '3':
        car_left(185);
        break;

      case 'R': case 'r': case '4':
        car_right(185);
        break;

      case 'G': case 'g':
        if (obstacleAhead) {
          car_stop();
          if (!brakeAlerted) {
            brakeAlerted = true;
            sendReply("BRAKE:<=20cm");
          }
        } else {
          driveMotors(true, fuzzyPwm / 2, true, fuzzyPwm);
        }
        break;

      case 'I': case 'i':
        if (obstacleAhead) {
          car_stop();
          if (!brakeAlerted) {
            brakeAlerted = true;
            sendReply("BRAKE:<=20cm");
          }
        } else {
          driveMotors(true, fuzzyPwm, true, fuzzyPwm / 2);
        }
        break;

      case 'H': case 'h':
        driveMotors(false, 95, false, 190);
        break;

      case 'J': case 'j':
        driveMotors(false, 190, false, 95);
        break;

      case 'S': case 's': case '0':
      default:
        car_stop();
        break;
    }
  }

  // 5. Periodic Non-Blocking Compact Telemetry (1 Hz)
  if (telemetryOn && (now - lastTelemetryTime >= TELEMETRY_INTERVAL_MS)) {
    lastTelemetryTime = now;
    sendCompactTelemetry();
  }

  delay(2);
}
