#include <Arduino.h>
#include "robot.h"

// Four 90 degree spins on the spot, set up the same way as in maze_run.
// The robot should end facing the way it started.
const int SPIN_SPEED = 150;
const int SPINS = 4;

long countL[SPINS], countR[SPINS], error[SPINS];

void setup() {
  robotBegin();
  Serial.begin(115200);
  moveSettleMs = 150;
  delay(3000);

  for (int i = 0; i < SPINS; i++) {
    turnLeft(90, SPIN_SPEED);
    readCounts(countL[i], countR[i]);
    error[i] = lastMoveError;
    delay(1000);
  }
}

void loop() {
  Serial.print(F("target per wheel: "));
  Serial.println((long)(PI * WHEEL_SPACING_MM / 4 * COUNTS_PER_MM));
  for (int i = 0; i < SPINS; i++) {
    Serial.print(F("spin "));
    Serial.print(i + 1);
    Serial.print(F("   L: "));
    Serial.print(countL[i]);
    Serial.print(F("   R: "));
    Serial.print(countR[i]);
    Serial.print(F("   error: "));
    Serial.println(error[i]);
  }
  delay(3000);
}
