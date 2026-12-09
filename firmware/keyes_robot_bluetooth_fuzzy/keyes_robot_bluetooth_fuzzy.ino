/**
 * =========================================================================================
 * Keyestudio 4WD Robot Arm Car (KS0489 PCA9685+TB6612 Shield) — Bluetooth + Fuzzy Logic FLC
 * Platform: Arduino Uno R3 + Keyestudio KS0489 4WD TB6612 Shield (PCA9685 @ I2C 0x47)
 *           (Also auto-falls back to direct TB6612 digital pins D4/D5/D2/D6 if no PCA9685)
 * Course:   Artificial Intelligence and Logic
 * =========================================================================================
 */

#include <Wire.h>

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

void driveMotors(bool leftFwd, int leftPwm8, bool rightFwd, int rightPwm8) {
  leftPwm8  = constrain(leftPwm8,  0, 255);
  rightPwm8 = constrain(rightPwm8, 0, 255);

  if (usePCA9685) {
    uint16_t left12  = (uint16_t)map(leftPwm8,  0, 255, 0, PCA_MAX_MOTOR_PWM);
    uint16_t right12 = (uint16_t)map(rightPwm8, 0, 255, 0, PCA_MAX_MOTOR_PWM);

    // KS0489 Official Mapping: M1/M2 (CH0-3) = Left, M3/M4 (CH4-7) = Right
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

void setup() {
  Wire.begin();
  Wire.setClock(100000);
  if (pcaProbe(0x47)) {
    usePCA9685 = true;
    pcaInit(0x47, 60.0f);
  } else if (pcaProbe(0x40)) {
    usePCA9685 = true;
    pcaInit(0x40, 60.0f);
  } else {
    pinMode(ML_CTRL, OUTPUT);
    pinMode(ML_PWM, OUTPUT);
    pinMode(MR_CTRL, OUTPUT);
    pinMode(MR_PWM, OUTPUT);
  }
  car_stop();
}

void loop() {
  delay(100);
}
