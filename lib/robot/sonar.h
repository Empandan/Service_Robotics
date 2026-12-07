#pragma once

#include <Arduino.h>

// HC-SR04 ultrasonic sensor on the front of the robot, facing forward
const int SONAR_TRIG = 2;
const int SONAR_ECHO = 3;

// Readings further than this count as no echo
const int SONAR_MAX_MM = 1500;

void sonarBegin();

// One reading in mm from the front of the sensor, 0 if no echo within SONAR_MAX_MM
int sonarPing();

// Median of three readings, 0 if no echo. Takes about 0.15 s.
int sonarMm();
