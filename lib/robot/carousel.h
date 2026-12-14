#pragma once

#include <Arduino.h>

// Link to the carousel board. Both lines are open drain: a board pulls its line
// LOW or lets go of it, and never drives it HIGH.
const int CAROUSEL_STEP = 9;    // to carousel D2, LOW = step
const int CAROUSEL_READY = 10;  // from carousel D4, LOW = ready

void carouselBegin();
bool carouselReady();

// Turns the carousel one pocket and waits for it. Returns false if the board
// did not answer.
bool carouselStep();
