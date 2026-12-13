/**
 * =========================================================================================
 * Robot Hardware Diagnostic Scanner (I2C PCA9685 + HC-SR04 Pin Scanner)
 * Course: EEE 2420 - Artificial Intelligence and Logic
 *
 * Purpose:
 *   1. Scans the I2C bus (A4=SDA, A5=SCL) to verify the Keyestudio KS0489 PCA9685 motor
 *      driver shield (expected address 0x47, plus ALLCALL 0x70).
 *   2. Checks the HC-SR04 ultrasonic sensor on the KS0489 default pins (D12/D13) and, if
 *      not found there, scans candidate digital pins automatically.
 *
 * Usage:
 *   1. Upload to Arduino Uno R3 via USB.
 *   2. Open Serial Monitor at 9600 baud.
 *   3. Place a flat object ~20-50 cm in front of the HC-SR04 sensor.
 * =========================================================================================
 */

#include <Wire.h>

const int candidatePins[] = {12, 13, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
const int numPins = sizeof(candidatePins) / sizeof(candidatePins[0]);

void scanI2C() {
  Serial.println("\n--- SCANNING I2C BUS (A4=SDA, A5=SCL) ---");
  int found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found I2C device at 0x");
      if (addr < 16) Serial.print("0");
      Serial.print(addr, HEX);
      if (addr == 0x47) Serial.print("  <-- Keyestudio KS0489 PCA9685 Motor Driver");
      else if (addr == 0x40) Serial.print("  <-- Generic PCA9685 PWM Driver");
      else if (addr == 0x70) Serial.print("  <-- PCA9685 ALLCALL Address");
      Serial.println();
      found++;
    }
  }
  if (found == 0) {
    Serial.println("No I2C devices found. Check KS0489 shield seating and power switch.");
  }
}

bool testUltrasonicPair(int trig, int echo, float &distOut) {
  pinMode(trig, OUTPUT);
  pinMode(echo, INPUT);

  digitalWrite(trig, LOW);
  delayMicroseconds(3);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(echo, HIGH, 25000);
  if (duration > 116 && duration < 24000) {
    float d = (duration * 0.0343f) / 2.0f;
    if (d >= 2.0f && d <= 200.0f) {
      distOut = d;
      return true;
    }
  }
  return false;
}

void scanUltrasonic() {
  Serial.println("\n--- SCANNING FOR HC-SR04 ULTRASONIC SENSOR ---");
  float dist = 0.0f;

  // Check standard KS0489 header (TRIG=12, ECHO=13) first
  if (testUltrasonicPair(12, 13, dist)) {
    Serial.print("[OK] HC-SR04 detected on KS0489 pins TRIG=D12, ECHO=D13 -> ");
    Serial.print(dist, 1);
    Serial.println(" cm");
    return;
  }

  for (int t = 0; t < numPins; t++) {
    for (int e = 0; e < numPins; e++) {
      if (t == e) continue;
      int trig = candidatePins[t];
      int echo = candidatePins[e];
      if (testUltrasonicPair(trig, echo, dist)) {
        Serial.print("[MATCH] HC-SR04 detected on TRIG=D");
        Serial.print(trig);
        Serial.print(", ECHO=D");
        Serial.print(echo);
        Serial.print(" -> ");
        Serial.print(dist, 1);
        Serial.println(" cm");
        return;
      }
      pinMode(trig, INPUT);
      pinMode(echo, INPUT);
      delay(10);
    }
  }

  Serial.println("No HC-SR04 echo detected. Check 5V/GND wiring and place an object 20-50 cm ahead.");
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  delay(500);

  Serial.println("===================================================");
  Serial.println("   KS0489 ROBOT HARDWARE DIAGNOSTIC SCANNER");
  Serial.println("===================================================");
  scanI2C();
  scanUltrasonic();
  Serial.println("\nSend 'R' to re-scan both, 'I' for I2C only, or 'U' for HC-SR04 only.");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'R' || c == 'r') {
      scanI2C();
      scanUltrasonic();
    } else if (c == 'I' || c == 'i') {
      scanI2C();
    } else if (c == 'U' || c == 'u') {
      scanUltrasonic();
    }
  }
  delay(100);
}
