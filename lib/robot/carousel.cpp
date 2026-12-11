#include "carousel.h"

const unsigned long ANSWER_MS = 1000;
const unsigned long STEP_TIMEOUT_MS = 3000;

static bool waitFor(int level, unsigned long timeout) {
  unsigned long start = millis();
  while (digitalRead(CAROUSEL_READY) != level) {
    if (millis() - start > timeout) return false;
  }
  return true;
}

void carouselBegin() {
  pinMode(CAROUSEL_STEP, INPUT);
  pinMode(CAROUSEL_READY, INPUT_PULLUP);
}

bool carouselReady() {
  return digitalRead(CAROUSEL_READY) == LOW;
}

bool carouselStep() {
  digitalWrite(CAROUSEL_STEP, LOW);
  pinMode(CAROUSEL_STEP, OUTPUT);
  bool started = waitFor(HIGH, ANSWER_MS);
  pinMode(CAROUSEL_STEP, INPUT);
  return started && waitFor(LOW, STEP_TIMEOUT_MS);
}
