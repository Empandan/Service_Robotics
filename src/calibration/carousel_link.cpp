#include <Arduino.h>
#include "carousel.h"

// Runs on the Leonardo. Asks the Uno for one step every 5 s and prints the
// answer. The motors are not used.
void setup() {
  carouselBegin();
  Serial.begin(115200);
}

void loop() {
  delay(5000);
  Serial.print(F("ready before: "));
  Serial.print(carouselReady() ? F("yes") : F("no"));
  Serial.println(carouselStep() ? F(", step done") : F(", no answer"));
}
