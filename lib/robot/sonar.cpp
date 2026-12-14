#include "sonar.h"

// Sound travels there and back
const float MM_PER_US = 0.343 / 2;
// Readings came out about 6% short against the walls of the maze
const float SCALE = 1.06;
// The echo starts a little after the trigger, so allow 1 ms on top
const unsigned long TIMEOUT_US = SONAR_MAX_MM / MM_PER_US + 1000;
// A module that heard nothing can hold ECHO high for up to about 38 ms,
// and late echoes of the last ping must die away before the next one
const unsigned long GAP_MS = 40;

void sonarBegin() {
  pinMode(SONAR_TRIG, OUTPUT);
  pinMode(SONAR_ECHO, INPUT);
  digitalWrite(SONAR_TRIG, LOW);
}

int sonarPing() {
  digitalWrite(SONAR_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(SONAR_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_TRIG, LOW);

  unsigned long us = pulseIn(SONAR_ECHO, HIGH, TIMEOUT_US);
  int mm = us * MM_PER_US * SCALE;
  if (us == 0 || mm > SONAR_MAX_MM) return 0;
  return mm;
}

int sonarMm() {
  int v[3];
  for (int i = 0; i < 3; i++) {
    v[i] = sonarPing();
    if (v[i] == 0) v[i] = SONAR_MAX_MM + 1;
    delay(GAP_MS);
  }
  // Median of three
  int lo = min(v[0], min(v[1], v[2]));
  int hi = max(v[0], max(v[1], v[2]));
  int median = v[0] + v[1] + v[2] - lo - hi;
  return median > SONAR_MAX_MM ? 0 : median;
}
