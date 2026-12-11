#include <Arduino.h>
#include <EEPROM.h>
#include <QTRSensors.h>
#include "robot.h"
#include "sonar.h"

// Measures where the sensors sit relative to the wheel axle. Follow the tape up
// to a right hand L turn, stop as soon as the line sensor reaches it, ping the
// wall ahead, spin 90 degrees left and ping the side wall.
// Run it on the powerbank, then plug into a computer to read the result.

// Gaps between the tape and the walls
const int FRONT_GAP_MM = 160;  // cross tape to the wall ahead
const int SIDE_GAP_MM = 156;   // left edge of the line to the left wall
const int TAPE_MM = 18;

const int FOLLOW_SPEED = 90;
const int SWEEP_SPEED = 100;
const int SPIN_SPEED = 150;
const float KP = 0.04;
const float KD = 0.2;
const uint16_t LINE_SEEN = 300;
const uint16_t BLACK = 600;

// Kept at the top of EEPROM, clear of the maze log
const int SAVE_ADDR = 1016;

QTRSensors qtr;
const uint8_t SensorCount = 8;
const uint8_t sensorPins[SensorCount] = {A0, A1, A2, A3, A4, A5, A6, A11};
uint16_t sensorValues[SensorCount];

bool resultMode = false;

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

bool lineSeen() {
  for (int i = 0; i < SensorCount; i++) {
    if (sensorValues[i] > LINE_SEEN) return true;
  }
  return false;
}

// The right outer sensors, 1 and 2, see the next leg
bool cornerSeen() {
  bool centre = sensorValues[3] > BLACK || sensorValues[4] > BLACK;
  return centre && (sensorValues[0] > BLACK || sensorValues[1] > BLACK);
}

void printResult() {
  int ahead, side;
  EEPROM.get(SAVE_ADDR, ahead);
  EEPROM.get(SAVE_ADDR + 2, side);
  Serial.print(F("wall ahead "));
  Serial.print(ahead);
  Serial.print(F(" mm, left wall "));
  Serial.print(side);
  Serial.println(F(" mm"));
  if (ahead <= 0 || side <= 0) {
    Serial.println(F("no result"));
    return;
  }
  int sonar = SIDE_GAP_MM + TAPE_MM / 2 - side;
  Serial.print(F("axle to ultrasonic "));
  Serial.print(sonar);
  Serial.print(F(" mm, axle to line sensor "));
  Serial.print(ahead + sonar - (FRONT_GAP_MM + TAPE_MM));
  Serial.println(F(" mm"));
}

void setup() {
  robotBegin();
  sonarBegin();
  Serial.begin(115200);

  unsigned long t = millis();
  while (millis() - t < 2000) {
    if (USBDevice.configured()) {
      resultMode = true;
      return;
    }
  }

  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, SensorCount);
  EEPROM.put(SAVE_ADDR, 0);
  EEPROM.put(SAVE_ADDR + 2, 0);
  delay(1000);

  sweep(1, 45);
  sweep(-1, 90);
  sweep(1, 45);
  delay(500);

  int lastError = 0;
  unsigned long start = millis();
  while (millis() - start < 15000) {
    // Sensor 1 is on the right
    int error = 3500 - (int)qtr.readLineBlack(sensorValues);
    if (!lineSeen() || cornerSeen()) break;
    int correction = KP * error + KD * (error - lastError);
    lastError = error;
    setMotors(FOLLOW_SPEED + correction, FOLLOW_SPEED - correction);
  }
  stopMotors();
  delay(1000);
  EEPROM.put(SAVE_ADDR, sonarMm());

  turnLeft(90, SPIN_SPEED);
  delay(500);
  EEPROM.put(SAVE_ADDR + 2, sonarMm());
}

void loop() {
  if (!resultMode || !Serial) return;
  printResult();
  delay(3000);
}
