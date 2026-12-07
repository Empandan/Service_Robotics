#include <Arduino.h>
#include "sonar.h"

// Ultrasonic sensor test. Wiring and pins are in lib/robot/sonar.h:
// VCC -> 5V, GND -> GND, TRIG -> pin 2, ECHO -> pin 3.
// Prints a single reading and the median of three, the one maze_run uses.

void setup() {
  sonarBegin();
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}  // Leonardo: wait for serial monitor
  Serial.println(F("Ultrasonic test"));
}

void loop() {
  int single = sonarPing();
  delay(40);
  int median = sonarMm();

  Serial.print(F("single "));
  if (single == 0) Serial.print(F("no echo"));
  else {
    Serial.print(single);
    Serial.print(F(" mm"));
  }
  Serial.print(F(", median "));
  if (median == 0) Serial.println(F("no echo"));
  else {
    Serial.print(median);
    Serial.println(F(" mm"));
  }
  delay(100);
}
