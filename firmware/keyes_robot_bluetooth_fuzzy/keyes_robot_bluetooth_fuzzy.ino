/**
 * =========================================================================================
 * Fuzzy Logic Obstacle Avoidance Robot — Keyestudio KS0489 4WD (PCA9685 + TB6612FNG)
 * Course:   EEE 2420 - Artificial Intelligence and Logic (Kirinyaga University)
 * Platform: Arduino Uno R3 + Keyestudio KS0489 4WD Shield (PCA9685 @ I2C 0x47)
 *           (Auto-fallback to direct TB6612 pins D4/D5/D2/D6 if no PCA9685 detected)
 * Sensor:   HC-SR04 Ultrasonic Distance Sensor (TRIG = D12, ECHO = D13)
 * Telemetry: USB Serial @ 9600 baud (Bluetooth disabled for standalone autonomous operation)
 *
 * Boot Behavior:
 *   - Starts directly in AUTONOMOUS FUZZY LOGIC MODE after a 2-second safety hold.
 *   - Continuously measures obstacle distance (65 ms ping interval + 3-sample median),
 *     computes triangular membership degrees (Near, Medium, Far), evaluates Rules R1..R3,
 *     defuzzifies via Weighted Average, and drives all 4 wheels proportionally forward.
 *   - Halts at d <= 20 cm (optional Reverse -> Turn evade toggled via 'E').
 *   - Streams live membership functions, fired rules, speed %, PWM8, and PCA12 at 4 Hz.
 *
 * USB Serial Commands (9600 baud):
 *   'A' / 'a' : Autonomous Fuzzy Logic Mode (default at power-on)
 *   'P' / 'p' : Bench / Pause-Motors Mode (motors OFF, live fuzzy sensor trace active)
 *   'S' / 's' : Emergency Stop (enters Bench / Pause-Motors Mode)
 *   'E' / 'e' : Toggle Evade Mode (OFF = Stop & Hold <= 20 cm, ON = Stop -> Reverse -> Turn)
 *   'W' / 'w' : Run single-wheel forward polarity test (M1 -> M2 -> M3 -> M4 one by one)
 *   'T' / 't' : Print full single-line fuzzy inference trace immediately
 *   'Z' / 'z' : Print complete MCU fuzzy verification table (10..200 cm)
 *   'K' / 'k' : Print hardware diagnostic report (I2C PCA9685 + HC-SR04)
 *   'V' / 'v' : Cycle telemetry verbosity (VERBOSE 4 Hz -> COMPACT 1 Hz -> OFF)
 * =========================================================================================
 */

#include <Wire.h>
#include "FuzzyLogicController.h"

// =========================================================================================
// ZERO-DEPENDENCY PCA9685 I2C DRIVER (KS0489 default = 0x47, fallback = 0x40)
// =========================================================================================
#define PCA9685_MODE1      0x00
#define PCA9685_PRESCALE   0xFE
#define PCA9685_LED0_ON_L  0x06

uint8_t pcaAddr    = 0;
bool    usePCA9685 = false;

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
  pcaWriteReg(PCA9685_MODE1, 0x00);
  delay(5);

  uint8_t oldmode = pcaReadReg(PCA9685_MODE1);
  uint8_t sleepmode = (oldmode & 0x7F) | 0x10;
  pcaWriteReg(PCA9685_MODE1, sleepmode);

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
  pcaSetPWM(ch, 0, high ? 4095 : 0);
}

uint16_t pcaReadChannelPwm(uint8_t ch) {
  if (!usePCA9685) return 0;
  uint8_t base = PCA9685_LED0_ON_L + 4 * ch;
  uint8_t offL = pcaReadReg(base + 2);
  uint8_t offH = pcaReadReg(base + 3);
  if (offH & 0x10) return 0;
  return ((uint16_t)(offH & 0x0F) << 8) | offL;
}

// =========================================================================================
// HARDWARE PIN DEFINITIONS
// =========================================================================================
// Direct TB6612 fallback pins (used only if PCA9685 is absent)
const int ML_CTRL = 4;
const int ML_PWM  = 5;
const int MR_CTRL = 2;
const int MR_PWM  = 6;

// HC-SR04 Ultrasonic Sensor Pins on KS0489 4-pin PH2.0 header
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// =========================================================================================
// MOTOR DIRECTION POLARITY (Per-Channel Invert Flags)
// =========================================================================================
// Left & Right TT motors are mounted 180 deg mirrored on the 4WD chassis.
// Inverting Left (CH0, CH2) fixes the spin-left issue so all 4 wheels drive FORWARD together.
// If the robot drives straight BACKWARD after this, swap true/false across left & right:
//   INVERT_M1_CH0 = false, INVERT_M2_CH2 = false, INVERT_M3_CH4 = true, INVERT_M4_CH6 = true.
// Send 'W' over Serial Monitor (9600 baud) with wheels lifted to verify each motor one by one.
const bool INVERT_M1_CH0 = true;   // Left Front  (PCA9685 CH0/CH1)
const bool INVERT_M2_CH2 = true;   // Left Rear   (PCA9685 CH2/CH3)
const bool INVERT_M3_CH4 = false;  // Right Front (PCA9685 CH4/CH5)
const bool INVERT_M4_CH6 = false;  // Right Rear  (PCA9685 CH6/CH7)

// =========================================================================================
// TIMING & FILTERING CONSTANTS
// =========================================================================================
const unsigned long PING_INTERVAL_MS          = 65;   // Strictly > 60 ms HC-SR04 echo settling
const unsigned long TELEMETRY_VERBOSE_MS      = 250;  // 4 Hz live fuzzy inference stream
const unsigned long TELEMETRY_COMPACT_MS      = 1000; // 1 Hz compact telemetry
const unsigned long BOOT_HOLD_MS              = 2000; // Safe motor-off hold after power-up

unsigned long lastPingTime      = 0;
unsigned long lastTelemetryTime = 0;

// 3-Sample Rolling Median Filter State + HC-SR04 Dropout Protection
float         distWindow[3]     = {200.0f, 200.0f, 200.0f};
int           distIdx           = 0;
unsigned long lastRawEchoUs     = 0;
float         lastRawDistCm     = 200.0f;
float         lastValidDistCm   = 200.0f;
uint8_t       timeoutStreak     = 0;
float         currentDistanceCm = 200.0f;

// Latest Fuzzy Logic Result
FLCResult latestFlc;

// Operational Modes (Bluetooth disabled — standalone autonomous + USB bench mode)
enum RobotMode {
  MODE_AUTONOMOUS, // Default: autonomous fuzzy slow-and-stop (optional evade via 'E')
  MODE_BENCH_TEST  // Motors held OFF while streaming live fuzzy calculations
};

enum TelemetryMode {
  TEL_VERBOSE = 0, // Full membership functions + active rules + outputs (4 Hz)
  TEL_COMPACT = 1, // Short single-line summary (1 Hz)
  TEL_OFF     = 2
};

RobotMode     currentMode   = MODE_AUTONOMOUS;
TelemetryMode telemetryMode = TEL_VERBOSE;
bool          evadeEnabled  = false; // Default false: clean slow-and-stop & hold at <= 20 cm ('E' toggles evade)

// Autonomous State Machine (non-blocking)
enum AutoState {
  AUTO_FUZZY_DRIVE = 0,
  AUTO_EVADE_STOP  = 1,
  AUTO_EVADE_REV   = 2,
  AUTO_EVADE_TURN  = 3
};

AutoState     autoState       = AUTO_FUZZY_DRIVE;
unsigned long autoActionStart = 0;

// Motor Output Cache (prevents redundant I2C writes every loop iteration)
bool lastLeftFwd   = true;
bool lastRightFwd  = true;
int  lastLeftPwm8  = -1;
int  lastRightPwm8 = -1;

// =========================================================================================
// AVR-SAFE FIXED-POINT FORMATTING HELPERS
// =========================================================================================
void splitFixed1(float val, int &whole, int &frac1) {
  if (val < 0.0f) val = 0.0f;
  int scaled = (int)floorf(val * 10.0f + 0.5f);
  whole = scaled / 10;
  frac1 = scaled % 10;
}

void splitFixed2(float val, int &whole, int &frac2) {
  if (val < 0.0f) val = 0.0f;
  int scaled = (int)floorf(val * 100.0f + 0.5f);
  whole = scaled / 100;
  frac2 = scaled % 100;
}

// =========================================================================================
// HC-SR04 ULTRASONIC ACQUISITION & 3-SAMPLE MEDIAN FILTER
// =========================================================================================
float measureDistanceRaw() {
  // Recover stuck-HIGH ECHO pin (common on HC-SR04 clone boards after missed echoes)
  if (digitalRead(ECHO_PIN) == HIGH) {
    pinMode(ECHO_PIN, OUTPUT);
    digitalWrite(ECHO_PIN, LOW);
    delay(2);
    pinMode(ECHO_PIN, INPUT);
    delay(5);
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30 ms timeout (~5.1 m)
  lastRawEchoUs = duration;

  // Dropout protection: require 3 consecutive timeouts before declaring path clear (200 cm).
  // Isolated 1-2 ping dropouts hold the last valid distance so the robot never surges into obstacles!
  if (duration == 0) {
    if (timeoutStreak < 255) timeoutStreak++;
    if (timeoutStreak >= 3) {
      lastValidDistCm = FuzzyLogicController::MAX_DISTANCE_CM;
      lastRawDistCm   = FuzzyLogicController::MAX_DISTANCE_CM;
      return FuzzyLogicController::MAX_DISTANCE_CM;
    }
    lastRawDistCm = lastValidDistCm;
    return lastValidDistCm;
  }

  timeoutStreak = 0;
  float dist = (duration * 0.0343f) / 2.0f;

  // Safety fix: very short echoes (< 2 cm) mean an object is right against the sensor,
  // NOT a clear path! Clamp to 2.0 cm so the <= 20 cm safety stop triggers reliably.
  if (dist < 2.0f) {
    lastValidDistCm = 2.0f;
    lastRawDistCm   = 2.0f;
    return 2.0f;
  }

  if (dist > FuzzyLogicController::MAX_DISTANCE_CM) {
    lastValidDistCm = FuzzyLogicController::MAX_DISTANCE_CM;
    lastRawDistCm   = FuzzyLogicController::MAX_DISTANCE_CM;
    return FuzzyLogicController::MAX_DISTANCE_CM;
  }

  lastValidDistCm = dist;
  lastRawDistCm   = dist;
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
// MOTOR DRIVER: KS0489 PCA9685 (I2C 0x47) + DIRECT TB6612 FALLBACK
// =========================================================================================
void car_stop();

void driveMotors(bool leftFwd, int leftPwm8, bool rightFwd, int rightPwm8) {
  leftPwm8  = constrain(leftPwm8,  0, 255);
  rightPwm8 = constrain(rightPwm8, 0, 255);

  if (leftPwm8 == 0 && rightPwm8 == 0) {
    car_stop();
    return;
  }

  if (leftFwd == lastLeftFwd && rightFwd == lastRightFwd &&
      leftPwm8 == lastLeftPwm8 && rightPwm8 == lastRightPwm8) {
    return;
  }
  lastLeftFwd   = leftFwd;
  lastRightFwd  = rightFwd;
  lastLeftPwm8  = leftPwm8;
  lastRightPwm8 = rightPwm8;

  if (usePCA9685) {
    uint16_t left12  = FuzzyLogicController::mapPwm8ToPca12(leftPwm8);
    uint16_t right12 = FuzzyLogicController::mapPwm8ToPca12(rightPwm8);

    // KS0489 Channel Map: M1/M2 (CH0..3) = Left, M3/M4 (CH4..7) = Right
    pcaSetPinFull(0, leftFwd  != INVERT_M1_CH0); pcaSetPWM(1, 0, left12);
    pcaSetPinFull(2, leftFwd  != INVERT_M2_CH2); pcaSetPWM(3, 0, left12);
    pcaSetPinFull(4, rightFwd != INVERT_M3_CH4); pcaSetPWM(5, 0, right12);
    pcaSetPinFull(6, rightFwd != INVERT_M4_CH6); pcaSetPWM(7, 0, right12);
  } else {
    digitalWrite(ML_CTRL, (leftFwd  != INVERT_M1_CH0) ? HIGH : LOW);
    analogWrite(ML_PWM, leftPwm8);
    digitalWrite(MR_CTRL, (rightFwd != INVERT_M3_CH4) ? HIGH : LOW);
    analogWrite(MR_PWM, rightPwm8);
  }
}

void car_front(int speed) { driveMotors(true,  speed, true,  speed); }
void car_back(int speed)  { driveMotors(false, speed, false, speed); }
void car_left(int speed)  { driveMotors(false, speed, true,  speed); }
void car_right(int speed) { driveMotors(true,  speed, false, speed); }

void car_stop() {
  if (lastLeftPwm8 == 0 && lastRightPwm8 == 0) {
    return;
  }
  lastLeftPwm8  = 0;
  lastRightPwm8 = 0;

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
// USB SERIAL TELEMETRY (ZERO-STACK-BUFFER PROGMEM STREAMING)
// =========================================================================================
void txPrint(const __FlashStringHelper* s)   { Serial.print(s); }
void txPrintln(const __FlashStringHelper* s) { Serial.println(s); }
void txPrint(const char* s)                  { Serial.print(s); }
void txPrintln(const char* s)                { Serial.println(s); }
void txPrint(char c)                         { Serial.print(c); }
void txPrint(int v)                          { Serial.print(v); }
void txPrint(unsigned int v)                 { Serial.print(v); }
void txPrint(unsigned long v)                { Serial.print(v); }
void txPrintln()                             { Serial.println(); }

// Single-wheel polarity test ('W'): runs M1..M4 forward one at a time (lift robot first!)
void runWheelDirectionTest() {
  car_stop();
  currentMode = MODE_BENCH_TEST;
  txPrintln(F("=== WHEEL FORWARD POLARITY TEST (M1..M4 one by one) ==="));
  if (!usePCA9685) {
    txPrintln(F("Testing LEFT (D4/D5) forward..."));
    driveMotors(true, 130, true, 0);
    delay(800);
    car_stop();
    delay(300);
    txPrintln(F("Testing RIGHT (D2/D6) forward..."));
    driveMotors(true, 0, true, 130);
    delay(800);
    car_stop();
    txPrintln(F("=== DONE (paused; send 'A' to resume autonomous) ==="));
    return;
  }

  const uint8_t dirCh[4]  = {0, 2, 4, 6};
  const uint8_t pwmCh[4]  = {1, 3, 5, 7};
  const bool    inv[4]    = {INVERT_M1_CH0, INVERT_M2_CH2, INVERT_M3_CH4, INVERT_M4_CH6};
  const uint16_t testPwm  = FuzzyLogicController::mapPwm8ToPca12(130);

  for (uint8_t i = 0; i < 4; i++) {
    txPrint(F("Motor M"));
    txPrint((int)(i + 1));
    txPrint(F(" (CH"));
    txPrint((int)dirCh[i]);
    txPrint(F("/CH"));
    txPrint((int)pwmCh[i]);
    txPrint(F(", invert="));
    txPrint(inv[i] ? F("true") : F("false"));
    txPrintln(F(") -> FORWARD"));
    pcaSetPinFull(dirCh[i], true != inv[i]);
    pcaSetPWM(pwmCh[i], 0, testPwm);
    delay(800);
    pcaSetPWM(dirCh[i], 0, 0);
    pcaSetPWM(pwmCh[i], 0, 0);
    delay(350);
  }
  lastLeftPwm8  = -1;
  lastRightPwm8 = -1;
  car_stop();
  txPrintln(F("=== DONE (paused; send 'A' to resume autonomous) ==="));
}

void txPrintPadded(unsigned int val, uint8_t width) {
  unsigned int limit = 1;
  for (uint8_t i = 1; i < width; i++) limit *= 10;
  while (limit > 1 && val < limit) {
    txPrint(' ');
    limit /= 10;
  }
  txPrint(val);
}

void txPrintFixed1(float val, uint8_t wholeWidth) {
  int w, f;
  splitFixed1(val, w, f);
  txPrintPadded((unsigned int)w, wholeWidth);
  txPrint('.');
  txPrint(f);
}

void txPrintFixed2(float val) {
  int w, f;
  splitFixed2(val, w, f);
  txPrint(w);
  txPrint('.');
  if (f < 10) txPrint('0');
  txPrint(f);
}

void txPrintHex2(uint8_t v) {
  static const char hex[] = "0123456789ABCDEF";
  txPrint(F("0x"));
  txPrint(hex[(v >> 4) & 0x0F]);
  txPrint(hex[v & 0x0F]);
}

const __FlashStringHelper* currentStateLabel() {
  if (currentMode == MODE_BENCH_TEST) return F("BENCH_PAUSE");
  switch (autoState) {
    case AUTO_EVADE_STOP: return F("AUTO_STOP");
    case AUTO_EVADE_REV:  return F("AUTO_REVERSE");
    case AUTO_EVADE_TURN: return F("AUTO_TURN");
    default:              return F("AUTO_FUZZY");
  }
}

// Compact single-line telemetry summary
void sendCompactTelemetry() {
  int dWhole = FuzzyLogicController::roundHalfUp(latestFlc.distanceCm);
  char modeChar = (currentMode == MODE_AUTONOMOUS) ? 'A' : 'P';
  txPrint(F("D:"));
  txPrint(dWhole);
  txPrint(F("cm P:"));
  txPrint(latestFlc.pwmValue);
  txPrint(' ');
  txPrint(modeChar);
  txPrintln();
}

// Full Fuzzy Inference Trace: Distance, Membership Degrees, Fired Rules, and Outputs
void sendVerboseFuzzyTelemetry(const FLCResult &flc) {
  txPrint(F("d="));
  txPrintFixed1(flc.distanceCm, 3);
  txPrint(F("cm | MF[N="));
  txPrintFixed2(flc.membership.muNear);
  txPrint(F(" M="));
  txPrintFixed2(flc.membership.muMedium);
  txPrint(F(" F="));
  txPrintFixed2(flc.membership.muFar);
  txPrint(F("] | Rules["));

  if (flc.rules.safetyStopActive) {
    txPrint(F("SAFETY_STOP(<=20cm->0%)"));
  } else {
    bool any = false;
    if (flc.rules.rule1NearSlow > 0.001f) {
      txPrint(F("R1(Near->30%)"));
      any = true;
    }
    if (flc.rules.rule2MedMedium > 0.001f) {
      if (any) txPrint(F(" + "));
      txPrint(F("R2(Med->60%)"));
      any = true;
    }
    if (flc.rules.rule3FarFast > 0.001f) {
      if (any) txPrint(F(" + "));
      txPrint(F("R3(Far->100%)"));
      any = true;
    }
    if (!any) {
      txPrint(F("NONE"));
    }
  }

  txPrint(F("] | Out:"));
  txPrintFixed1(flc.speedPercent, 3);
  txPrint(F("% PWM8="));
  txPrintPadded((unsigned int)flc.pwmValue, 3);
  txPrint(F(" PCA12="));
  txPrintPadded((unsigned int)flc.pca12Value, 4);
  txPrint(F(" | "));
  txPrintln(currentStateLabel());
}

// On-MCU Fuzzy Verification Table ('Z'): proves exact math directly on ATmega328P
void sendMcuFuzzySelfTestTable() {
  static const int testDists[] = {10, 20, 25, 35, 50, 65, 80, 95, 110, 125, 140, 200};
  txPrintln(F("=== MCU FUZZY CONTROLLER VERIFICATION TABLE (ATmega328P) ==="));
  txPrintln(F("MFs: Near(0,0,80) Med(20,80,140) Far(80,140,140) | Rules: R1=30% R2=60% R3=100% | Stop<=20cm"));
  for (uint8_t i = 0; i < sizeof(testDists) / sizeof(testDists[0]); i++) {
    FLCResult r = FuzzyLogicController::compute((float)testDists[i]);
    sendVerboseFuzzyTelemetry(r);
  }
  txPrintln(F("=== END VERIFICATION TABLE ==="));
}

// Hardware Diagnostic Report ('K')
void sendDiagnosticReport() {
  txPrintln(F("=== KS0489 HARDWARE DIAGNOSTIC ==="));
  if (usePCA9685) {
    txPrint(F("DRIVER: PCA9685 FOUND @ I2C "));
    txPrintHex2(pcaAddr);
    txPrint(F(" (4WD CH0-7, cap="));
    txPrint((unsigned int)FuzzyLogicController::PCA_MAX_MOTOR_PWM);
    txPrintln(F(")"));
  } else {
    txPrintln(F("DRIVER: NO PCA9685 -> DIRECT TB6612 (D4/5, D2/6)"));
  }

  int foundCount = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (pcaProbe(a)) {
      txPrint(F("I2C_DEV: "));
      txPrintHex2(a);
      txPrintln();
      foundCount++;
    }
  }
  if (foundCount == 0) {
    txPrintln(F("I2C_DEV: NONE"));
  }

  txPrint(F("HCSR04(D12/D13): rawEcho="));
  txPrint(lastRawEchoUs);
  txPrint(F("us raw="));
  txPrintFixed1(lastRawDistCm, 1);
  txPrint(F("cm median="));
  txPrintFixed1(currentDistanceCm, 1);
  txPrint(F("cm timeouts="));
  txPrint((int)timeoutStreak);
  txPrintln();

  if (usePCA9685) {
    txPrint(F("PCA_HW_PWM: M1(CH1)="));
    txPrint((unsigned int)pcaReadChannelPwm(1));
    txPrint(F(" M2(CH3)="));
    txPrint((unsigned int)pcaReadChannelPwm(3));
    txPrint(F(" M3(CH5)="));
    txPrint((unsigned int)pcaReadChannelPwm(5));
    txPrint(F(" M4(CH7)="));
    txPrint((unsigned int)pcaReadChannelPwm(7));
    txPrint(F(" DIR(0,2,4,6)="));
    txPrint((unsigned int)pcaReadChannelPwm(0));
    txPrint(',');
    txPrint((unsigned int)pcaReadChannelPwm(2));
    txPrint(',');
    txPrint((unsigned int)pcaReadChannelPwm(4));
    txPrint(',');
    txPrint((unsigned int)pcaReadChannelPwm(6));
    txPrintln();
  }
  sendVerboseFuzzyTelemetry(latestFlc);
}

// =========================================================================================
// COMMAND PROCESSOR (USB SERIAL ONLY — BLUETOOTH DISABLED)
// =========================================================================================
void processCommand(char cmd) {
  if (cmd == '\r' || cmd == '\n' || cmd == ' ') return;

  switch (cmd) {
    case 'A': case 'a':
      currentMode = MODE_AUTONOMOUS;
      autoState   = AUTO_FUZZY_DRIVE;
      txPrintln(F("MODE:AUTO_FUZZY"));
      break;

    case 'P': case 'p':
    case 'S': case 's': case '0':
      currentMode = MODE_BENCH_TEST;
      car_stop();
      txPrintln(F("MODE:BENCH_PAUSE (Motors OFF, live fuzzy telemetry ON)"));
      break;

    case 'W': case 'w':
      runWheelDirectionTest();
      break;

    case 'T': case 't': case '?':
      sendVerboseFuzzyTelemetry(latestFlc);
      break;

    case 'Z': case 'z':
      car_stop();
      sendMcuFuzzySelfTestTable();
      break;

    case 'K': case 'k':
      sendDiagnosticReport();
      break;

    case 'E': case 'e':
      evadeEnabled = !evadeEnabled;
      autoState = AUTO_FUZZY_DRIVE;
      txPrintln(evadeEnabled ? F("EVADE:ON (Stop -> Reverse -> Turn)") : F("EVADE:OFF (Stop & Hold <=20cm)"));
      break;

    case 'V': case 'v':
      if (telemetryMode == TEL_VERBOSE) {
        telemetryMode = TEL_COMPACT;
        txPrintln(F("TEL:COMPACT"));
      } else if (telemetryMode == TEL_COMPACT) {
        telemetryMode = TEL_OFF;
        txPrintln(F("TEL:OFF"));
      } else {
        telemetryMode = TEL_VERBOSE;
        txPrintln(F("TEL:VERBOSE"));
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
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  delay(350);

  // Auto-detect Keyestudio KS0489 PCA9685 (0x47, fallback 0x40)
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
    pinMode(ML_PWM,  OUTPUT);
    pinMode(MR_CTRL, OUTPUT);
    pinMode(MR_PWM,  OUTPUT);
  }
  car_stop();

  // Prime 3-sample median filter with HC-SR04-safe 65 ms spacing
  for (int i = 0; i < 3; i++) {
    updateFilteredDistance();
    delay(PING_INTERVAL_MS);
  }
  latestFlc = FuzzyLogicController::compute(currentDistanceCm);

  txPrintln(usePCA9685 ? F("KS0489 FUZZY ROBOT READY (PCA9685, AUTONOMOUS ONLY)") : F("FUZZY ROBOT READY (DIRECT TB6612, AUTONOMOUS ONLY)"));
  sendDiagnosticReport();
  txPrintln(F("Starting AUTONOMOUS FUZZY MODE in 2 seconds (send 'P' pause, 'W' wheel test, 'Z' table)..."));

  // 2-second safe hold so user can set the robot down or send 'P'/'W' before wheels move
  unsigned long holdStart = millis();
  while (millis() - holdStart < BOOT_HOLD_MS) {
    while (Serial.available() > 0) processCommand((char)Serial.read());
    delay(10);
  }
}

// =========================================================================================
// MAIN CONTROL LOOP
// =========================================================================================
void loop() {
  // 1. Poll USB Serial
  while (Serial.available() > 0) {
    processCommand((char)Serial.read());
  }

  // 2. Non-blocking Ultrasonic Sampling (65 ms interval + 3-sample median)
  unsigned long now = millis();
  if (now - lastPingTime >= PING_INTERVAL_MS) {
    lastPingTime = now;
    updateFilteredDistance();
    latestFlc = FuzzyLogicController::compute(currentDistanceCm);
  }

  // 3. Execute Current Mode
  if (currentMode == MODE_BENCH_TEST) {
    car_stop();

  } else {
    if (!evadeEnabled) {
      // Pure Fuzzy Slow-and-Stop Mode (default): smoothly decelerates 140->21 cm,
      // halts completely at d <= 20 cm, and stays stopped until obstacle clears.
      if (latestFlc.isStopped) {
        car_stop();
        if (autoState != AUTO_EVADE_STOP) {
          autoState = AUTO_EVADE_STOP;
          txPrintln(F("EVENT:SAFETY_STOP(<=20cm) -> HALTED"));
        }
      } else {
        if (autoState == AUTO_EVADE_STOP) {
          txPrintln(F("EVENT:PATH_CLEAR(>20cm) -> RESUME"));
        }
        autoState = AUTO_FUZZY_DRIVE;
        car_front(latestFlc.pwmValue);
      }
    } else {
      // Optional Evasive Roaming Mode (enabled with 'E'): Full Stop (800 ms) -> Reverse -> Turn
      if (latestFlc.isStopped && autoState == AUTO_FUZZY_DRIVE) {
        autoState       = AUTO_EVADE_STOP;
        autoActionStart = now;
        car_stop();
        txPrintln(F("EVENT:SAFETY_STOP(<=20cm) -> EVADE"));
      }

      if (autoState == AUTO_EVADE_STOP) {
        car_stop();
        if (now - autoActionStart >= 800) {
          autoState       = AUTO_EVADE_REV;
          autoActionStart = now;
        }
      } else if (autoState == AUTO_EVADE_REV) {
        car_back(153); // Medium reverse speed (60%)
        if (now - autoActionStart >= 320) {
          autoState       = AUTO_EVADE_TURN;
          autoActionStart = now;
        }
      } else if (autoState == AUTO_EVADE_TURN) {
        car_right(170); // Pivot right to clear obstacle
        if (now - autoActionStart >= 360) {
          car_stop();
          updateFilteredDistance();
          latestFlc = FuzzyLogicController::compute(currentDistanceCm);
          autoState = AUTO_FUZZY_DRIVE;
        }
      } else {
        car_front(latestFlc.pwmValue);
      }
    }
  }

  // 4. Periodic Live Fuzzy Telemetry
  if (telemetryMode == TEL_VERBOSE && (now - lastTelemetryTime >= TELEMETRY_VERBOSE_MS)) {
    lastTelemetryTime = now;
    sendVerboseFuzzyTelemetry(latestFlc);
  } else if (telemetryMode == TEL_COMPACT && (now - lastTelemetryTime >= TELEMETRY_COMPACT_MS)) {
    lastTelemetryTime = now;
    sendCompactTelemetry();
  }

  delay(5);
}
