#include <Arduino.h>
#include <QTRSensors.h>
#include "robot.h"
#include "sonar.h"

// Follows the tape until the ultrasonic finds a cylinder, spins 180 degrees
// and backs it into the carousel pocket, then spins round again and follows the
// tape on until it ends. The carousel is not turned.

// Distances from the wheel axle
const float SONAR_AHEAD_MM = 127.5;
const float TURN_AT_MM = 200;  // to the cylinder centre when spinning
const float SEATED_MM = 115;   // to the cylinder centre in the pocket

const float CYLINDER_RADIUS_MM = 20;
const int DETECT_MM = 250;     // sensor reading that counts as a cylinder

const int FOLLOW_SPEED = 90;
const int BACK_SPEED = 90;
const int SWEEP_SPEED = 100;
const int SPIN_SPEED = 150;
const float KP = 0.04;
const float KD = 0.2;
const uint16_t LINE_SEEN = 300;
const unsigned long PING_EVERY_MS = 60;

QTRSensors qtr;
const uint8_t SensorCount = 8;
const uint8_t sensorPins[SensorCount] = {A0, A1, A2, A3, A4, A5, A6, A11};
uint16_t sensorValues[SensorCount];

void sweep(int dir, float degrees) {
  long target = degrees / 360.0 * PI * WHEEL_SPACING_MM * COUNTS_PER_MM;
  resetCounts();
  setMotors(-dir * SWEEP_SPEED, dir * SWEEP_SPEED);
  unsigned long start = millis();
  long l = 0, r = 0;
  while ((abs(l) + abs(r)) / 2 < target && millis() - start < 5000) {
    qtr.calibrate();
    readCounts(l, r);
  }
  stopMotors();
  delay(200);
}

int lastError = 0;

// One reading of the line sensor and the matching motor speeds
void followStep() {
  // Sensor 1 is on the right
  int error = 3500 - (int)qtr.readLineBlack(sensorValues);
  int correction = KP * error + KD * (error - lastError);
  lastError = error;
  setMotors(FOLLOW_SPEED + correction, FOLLOW_SPEED - correction);
}

bool lineSeen() {
  for (int i = 0; i < SensorCount; i++) {
    if (sensorValues[i] > LINE_SEEN) return true;
  }
  return false;
}

void followToEnd() {
  lastError = 0;
  unsigned long start = millis();
  do {
    followStep();
  } while (lineSeen() && millis() - start < 15000);
  stopMotors();
}

// Follows the line until something is within DETECT_MM. Returns the reading
// taken standing still, or 0 if nothing turned up.
int findCylinder() {
  unsigned long start = millis();
  unsigned long lastPing = 0;
  while (millis() - start < 15000) {
    followStep();

    if (millis() - lastPing < PING_EVERY_MS) continue;
    lastPing = millis();
    int mm = sonarPing();
    if (mm == 0 || mm > DETECT_MM) continue;

    stopMotors();
    delay(500);
    mm = sonarMm();
    if (mm > 0 && mm <= DETECT_MM) return mm;
  }
  stopMotors();
  return 0;
}

void setup() {
  robotBegin();
  sonarBegin();
  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, SensorCount);
  delay(3000);

  sweep(1, 45);
  sweep(-1, 90);
  sweep(1, 45);
  delay(500);

  int mm = findCylinder();
  if (mm == 0) return;

  float centre = SONAR_AHEAD_MM + mm + CYLINDER_RADIUS_MM;
  if (centre > TURN_AT_MM) forward(centre - TURN_AT_MM, FOLLOW_SPEED);
  else backward(TURN_AT_MM - centre, FOLLOW_SPEED);

  turnLeft(180, SPIN_SPEED);
  backward(TURN_AT_MM - SEATED_MM, BACK_SPEED);
  delay(500);
  turnLeft(180, SPIN_SPEED);
  followToEnd();
}

void loop() {}
