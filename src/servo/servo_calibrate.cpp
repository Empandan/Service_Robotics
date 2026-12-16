#include <Arduino.h>
#include <EEPROM.h>
#include <Servo.h>

// Runs on the second Leonardo. Calibrates a continuous rotation servo over
// USB (115200 baud). Type ? for the command list.
//
// Typical order:
//   1. g      sweep the pulse around the stop point, note where it stops
//   2. c1495  set the stop pulse to the middle of that dead band
//   3. p1600  pick a run pulse (further from the stop pulse = faster)
//   4. m      time one full turn: press any key when it has gone round once
//   5. t540   run for a set time, adjust until it turns the angle you want
//   6. r10    repeat that run 10 times to see how much it drifts
//   7. e      save the stop pulse, run pulse and run time to EEPROM
const int SERVO_PIN = 9;

const int MIN_US = 1000;
const int MAX_US = 2000;
const int SWEEP_RANGE_US = 100;  // the sweep covers stop +- this
const int SWEEP_STEP_US = 5;
const int SWEEP_HOLD_MS = 800;
const int SETTLE_MS = 200;  // stop pulse held after a run before detaching
const int REPEAT_GAP_MS = 1000;

const int EEPROM_ADDR = 0;
const uint16_t EEPROM_MAGIC = 0x5E7C;

struct Settings {
  uint16_t magic;
  int stopUs;
  int runUs;
  int runMs;
};

Settings cfg = {EEPROM_MAGIC, 1500, 1600, 540};

Servo servo;
int nowUs = 0;  // pulse being sent, 0 when detached

char line[16];
int lineLen = 0;

void output(int us) {
  us = constrain(us, MIN_US, MAX_US);
  if (!servo.attached()) servo.attach(SERVO_PIN);
  servo.writeMicroseconds(us);
  nowUs = us;
}

void off() {
  servo.detach();
  nowUs = 0;
}

// Stop pulse for a moment so it brakes, then no pulses so it cannot creep
void stopAndRelease() {
  output(cfg.stopUs);
  delay(SETTLE_MS);
  off();
}

bool keyPressed() {
  if (!Serial.available()) return false;
  while (Serial.available()) Serial.read();
  return true;
}

void printSettings() {
  Serial.print(F("stop "));
  Serial.print(cfg.stopUs);
  Serial.print(F(" us, run "));
  Serial.print(cfg.runUs);
  Serial.print(F(" us ("));
  int diff = cfg.runUs - cfg.stopUs;
  if (diff > 0) Serial.print('+');
  Serial.print(diff);
  Serial.print(F("), run time "));
  Serial.print(cfg.runMs);
  Serial.print(F(" ms, output "));
  if (nowUs) {
    Serial.print(nowUs);
    Serial.println(F(" us"));
  } else {
    Serial.println(F("off"));
  }
}

void printHelp() {
  Serial.println(F("--- servo calibration ---"));
  Serial.println(F("p<us>   spin at this pulse until told otherwise, e.g. p1600"));
  Serial.println(F("+ -     run pulse +-10 us and spin at it"));
  Serial.println(F("] [     run pulse +-1 us and spin at it"));
  Serial.println(F("x       send the stop pulse (holds)"));
  Serial.println(F("o       off: no pulses at all"));
  Serial.println(F("c<us>   set the stop pulse, e.g. c1495 (c alone: use current)"));
  Serial.println(F("g       sweep around the stop pulse to find the dead band"));
  Serial.println(F("m       spin at the run pulse, any key stops it and prints ms"));
  Serial.println(F("t<ms>   one timed run at the run pulse (t alone: last time)"));
  Serial.println(F("r<n>    n timed runs, 1 s apart, to measure drift"));
  Serial.println(F("e       save settings to EEPROM"));
  Serial.println(F("?       show this and the settings"));
  Serial.println(F("Any key stops g, m and r."));
}

void sweep() {
  Serial.println(F("Sweeping. Note the pulses where it stops and starts."));
  for (int us = cfg.stopUs - SWEEP_RANGE_US; us <= cfg.stopUs + SWEEP_RANGE_US;
       us += SWEEP_STEP_US) {
    output(us);
    Serial.print(us);
    Serial.print(F(" us ("));
    int diff = us - cfg.stopUs;
    if (diff > 0) Serial.print('+');
    Serial.print(diff);
    Serial.println(')');
    unsigned long start = millis();
    while (millis() - start < SWEEP_HOLD_MS) {
      if (keyPressed()) {
        Serial.println(F("sweep stopped"));
        stopAndRelease();
        return;
      }
    }
  }
  stopAndRelease();
  Serial.println(F("sweep done. Set the stop pulse to the middle of the dead band with c<us>."));
}

void measureTurn() {
  Serial.println(F("Spinning. Press any key when it has made one full turn."));
  output(cfg.runUs);
  unsigned long start = millis();
  while (!keyPressed()) {}
  unsigned long ms = millis() - start;
  stopAndRelease();
  Serial.print(ms);
  Serial.print(F(" ms per turn at "));
  Serial.print(cfg.runUs);
  Serial.print(F(" us -> "));
  Serial.print(360000.0 / ms, 1);
  Serial.println(F(" deg/s"));
  Serial.print(F("For 1/n of a turn use about "));
  Serial.print(ms);
  Serial.println(F(" / n ms (a little longer: it has to speed up)."));
}

void timedRun() {
  output(cfg.runUs);
  delay(cfg.runMs);
  stopAndRelease();
}

void repeatRuns(int n) {
  for (int i = 1; i <= n; i++) {
    Serial.print(F("run "));
    Serial.print(i);
    Serial.print('/');
    Serial.println(n);
    timedRun();
    unsigned long start = millis();
    while (i < n && millis() - start < REPEAT_GAP_MS) {
      if (keyPressed()) {
        Serial.println(F("runs stopped"));
        return;
      }
    }
  }
  Serial.println(F("done. Compare the total angle with n times the angle you want."));
}

void loadSettings() {
  Settings saved;
  EEPROM.get(EEPROM_ADDR, saved);
  if (saved.magic == EEPROM_MAGIC) {
    cfg = saved;
    Serial.println(F("settings loaded from EEPROM"));
  } else {
    Serial.println(F("no saved settings, using defaults"));
  }
}

void saveSettings() {
  cfg.magic = EEPROM_MAGIC;
  EEPROM.put(EEPROM_ADDR, cfg);
  Serial.println(F("saved"));
}

// Commands that take a number: the line is run when Enter arrives
void runLine() {
  line[lineLen] = '\0';
  char cmd = line[0];
  bool hasNum = lineLen > 1;
  int num = atoi(line + 1);
  lineLen = 0;

  if (cmd == 'p') {
    if (!hasNum) return;
    cfg.runUs = constrain(num, MIN_US, MAX_US);
    output(cfg.runUs);
  } else if (cmd == 'c') {
    if (hasNum) cfg.stopUs = constrain(num, MIN_US, MAX_US);
    else if (nowUs) cfg.stopUs = nowUs;
    output(cfg.stopUs);
  } else if (cmd == 't') {
    if (hasNum) cfg.runMs = max(num, 1);
    timedRun();
  } else if (cmd == 'r') {
    repeatRuns(hasNum ? max(num, 1) : 5);
  }
  printSettings();
}

void setup() {
  Serial.begin(115200);
  // The Leonardo's USB serial needs a moment, carry on without a monitor
  while (!Serial && millis() < 3000) {}
  loadSettings();
  printHelp();
  printSettings();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();

  // Building a command with a number
  if (lineLen > 0) {
    if (c == '\n' || c == '\r') {
      runLine();
    } else if (lineLen < (int)sizeof(line) - 1) {
      line[lineLen++] = c;
    }
    return;
  }

  switch (c) {
    case 'p':
    case 'c':
    case 't':
    case 'r':
      line[lineLen++] = c;
      return;
    case '+': cfg.runUs += 10; output(cfg.runUs); break;
    case '-': cfg.runUs -= 10; output(cfg.runUs); break;
    case ']': cfg.runUs += 1; output(cfg.runUs); break;
    case '[': cfg.runUs -= 1; output(cfg.runUs); break;
    case 'x': output(cfg.stopUs); break;
    case 'o': off(); break;
    case 'g': sweep(); break;
    case 'm': measureTurn(); break;
    case 'e': saveSettings(); break;
    case '?':
    case 'h': printHelp(); break;
    default: return;  // newlines and unknown keys
  }
  cfg.runUs = constrain(cfg.runUs, MIN_US, MAX_US);
  printSettings();
}
