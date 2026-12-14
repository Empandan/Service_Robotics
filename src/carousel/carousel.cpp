#include <Arduino.h>
#include <Servo.h>

// Runs on the second Leonardo. Each time the robot pulls STEP low the carousel
// makes the next move of a run: 60 degrees to line up an opening, 120 after the
// first and second cylinder, 60 after the third to close. It starts closed and
// empty. Over USB: s makes a move, r starts over, + and - change the next move's
// time, f and b the servo pulse.
const int STEP_PIN = 2;
const int READY_PIN = 4;
const int SERVO_PIN = 9;

const int STOP_US = 1500;
int runUs = 1600;  // above STOP_US turns one way, below it the other
// Move times in order. The 60 degree ones are half of a full step and may need
// tuning.
const int MOVES = 4;
const int DEGREES_OF[MOVES] = {60, 120, 120, 60};
int stepMs[MOVES] = {300, 550, 580, 360};
int next = 0;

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
  Serial.print(F("next move: "));
  Serial.print(DEGREES_OF[next]);
  Serial.print(F(" degrees, "));
  Serial.print(stepMs[next]);
  Serial.print(F(" ms, pulse "));
  Serial.print(runUs);
  Serial.println(F(" us"));
}

// The servo gets no pulses between steps, so it cannot creep
void step() {
  setReady(false);
  servo.attach(SERVO_PIN);
  servo.writeMicroseconds(runUs);
  delay(stepMs[next]);
  next = (next + 1) % MOVES;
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
      printSettings();
    }
  }

  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 's') step();
  else if (c == 'r') next = 0;
  else if (c == '+') stepMs[next] += 10;
  else if (c == '-') stepMs[next] -= 10;
  else if (c == 'f') runUs += 10;
  else if (c == 'b') runUs -= 10;
  else return;
  printSettings();
}
