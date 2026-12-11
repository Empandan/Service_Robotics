#pragma once

#include <Arduino.h>

// Link to the carousel Uno. Both lines are open drain: a board pulls its line
// LOW or lets go of it, and never drives it HIGH.
const int CAROUSEL_STEP = 9;    // to Uno D2, LOW = step
const int CAROUSEL_READY = 10;  // from Uno D4, LOW = ready

void carouselBegin();
bool carouselReady();

// Turns the carousel one pocket and waits for it. Returns false if the Uno
// did not answer.
bool carouselStep();
