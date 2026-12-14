#include <Arduino.h>
#include "carousel.h"

// Runs on the robot Leonardo and goes through loading the carousel once, with
// the same requests as maze_run: line up an opening, a step after each of three
// cylinders, the last one closing. Push a cylinder in during each pause. The
// motors are not used. Power both boards up together. Plugged into a computer it
// does nothing, as maze_run.
const unsigned long LOAD_MS = 5000;

void move() {
  Serial.println(carouselStep() ? F("moved") : F("no answer"));
}

void setup() {
  carouselBegin();
  Serial.begin(115200);

  unsigned long t = millis();
  while (millis() - t < 2000) {
    if (USBDevice.configured()) return;
  }
  while (!carouselReady()) {}
  delay(1000);

  move();
  for (int i = 1; i <= 3; i++) {
    delay(LOAD_MS);
    move();
  }
}

void loop() {}
