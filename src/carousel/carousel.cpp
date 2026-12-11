#include <Arduino.h>
#include <Servo.h>

// Runs on the Uno. Turns the carousel one pocket each time the Leonardo pulls
// STEP low. Over USB: s steps, + and - change the step time, f and b the
// servo pulse.
const int STEP_PIN = 2;
const int READY_PIN = 4;
const int SERVO_PIN = 9;

const int STOP_US = 1500;
int runUs = 1600;  // above STOP_US turns one way, below it the other
int stepMs = 400;

Servo servo;
// A STEP line that has never been high is a Leonardo with no power
bool armed = false;

void setReady(bool ready) {
  if (ready) {
    digitalWrite(READY_PIN, LOW);
    pinMode(READY_PIN, OUTPUT);
  } else {
    pinMode(READY_PIN, INPUT);
  }
}

void printSettings() {
  Serial.print(F("step time "));
  Serial.print(stepMs);
  Serial.print(F(" ms, pulse "));
  Serial.print(runUs);
  Serial.println(F(" us"));
}

// The servo gets no pulses between steps, so it cannot creep
void step() {
  setReady(false);
  servo.attach(SERVO_PIN);
  servo.writeMicroseconds(runUs);
  delay(stepMs);
  servo.writeMicroseconds(STOP_US);
  delay(200);
  servo.detach();
  setReady(true);
}

void setup() {
  pinMode(STEP_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(500);
  setReady(true);
  printSettings();
}

void loop() {
  if (digitalRead(STEP_PIN) == HIGH) {
    armed = true;
  } else if (armed) {
    delay(5);
    if (digitalRead(STEP_PIN) == LOW) {
      armed = false;
      Serial.println(F("step from the Leonardo"));
      step();
    }
  }

  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 's') step();
  else if (c == '+') stepMs += 20;
  else if (c == '-') stepMs -= 20;
  else if (c == 'f') runUs += 10;
  else if (c == 'b') runUs -= 10;
  else return;
  printSettings();
}
