#include <Arduino.h>
#include <EEPROM.h>
#include <QTRSensors.h>
#include "maze.h"
#include "robot.h"

// Stop after this event (1 = start, 25 = end of the route)
const int MAX_EVENT = 25;

const float SENSOR_TO_AXLE_MM = 63.0;
// Search window around the expected trigger point. It grows with segment
// length because corners make the measured distance come up short.
const float WINDOW_MM = 150.0;
const float WINDOW_PER_MM = 0.04;
const float WINDOW_MAX_MM = 300.0;
// The window never opens before the sensor is this far past the last corner
const float CORNER_MARGIN_MM = 60.0;
const float GAP_CAP_MM = 450.0;

const bool SENSOR_1_ON_LEFT = false;
// Fast between events, slow for the last stretch before each one so
// branches, line ends and cell centres stay accurate, slower still across gaps
const int FAST_SPEED = 200;
const int SLOW_SPEED = 130;
const int GAP_SPEED = 120;
const int TURN_SPEED_MAZE = 150;
// Drop to SLOW_SPEED this far before the event's search window opens
const float SLOW_DOWN_MM = 150.0;
// A line end closer than this to the last event is not taken as the next
// event; it is the sensor briefly coming off the line after a turn
const float LINE_END_MIN_MM = 80.0;
// While following, neither wheel goes more than this above the set speed
const int WHEEL_HEADROOM = 20;
const float KP = 0.04;
const float KD = 0.2;

const int SWEEP_SPEED = 100;
const int PIVOT_SPEED = 100;
const float PIVOT_MAX_DEG = 120;
const uint16_t LINE_SEEN = 300;
const uint16_t BLACK = 600;

QTRSensors qtr;
const uint8_t SensorCount = 8;
const uint8_t sensorPins[SensorCount] = {A0, A1, A2, A3, A4, A5, A6, A11};
uint16_t sensorValues[SensorCount];

MazeEvent events[MAX_EVENTS];
int eventCount = 0;

// Axle distance from the last event's cell centre is the encoder distance plus this
float segmentOffset = 0;
int lastError = 0;
bool logMode = false;

enum StopCode : uint8_t { STOP_NONE, STOP_MAP, STOP_LOST, STOP_PAST, STOP_GAP, STOP_MAX, STOP_DONE };
const char *const STOP_TEXT[] = {
  "run did not finish (power lost or reset?)",
  "maze map has errors",
  "line lost between events",
  "drove past the event",
  "no line after the gap",
  "reached MAX_EVENT",
  "route finished",
};
StopCode stopCode = STOP_NONE;

enum How : uint8_t { HOW_BRANCH, HOW_LINE_END, HOW_DISTANCE };
const char *const HOW_TEXT[] = {"branch seen", "line ended", "not seen, going by distance"};

// EEPROM log: magic, entry count, stop code, event it stopped before, then entries
struct LogEntry {
  uint8_t event;
  uint8_t row;
  uint8_t col;
  char action;
  uint8_t how;
  int16_t expected;
  int16_t measured;
  int16_t turnError;
};

const uint8_t LOG_MAGIC = 0x5B;
const int LOG_HEADER = 4;

void logStart() {
  EEPROM.update(0, LOG_MAGIC);
  EEPROM.update(1, 0);
  EEPROM.update(2, STOP_NONE);
  EEPROM.update(3, 0);
}

void logEvent(const LogEntry &entry) {
  uint8_t count = EEPROM.read(1);
  int addr = LOG_HEADER + count * sizeof(LogEntry);
  if (addr + (int)sizeof(LogEntry) > (int)EEPROM.length()) return;
  EEPROM.put(addr, entry);
  EEPROM.update(1, count + 1);
}

void logStop(StopCode code, int beforeEvent) {
  stopCode = code;
  EEPROM.update(2, code);
  EEPROM.update(3, beforeEvent);
}

void printEntry(const LogEntry &e) {
  Serial.print(F("event "));
  Serial.print(e.event);
  Serial.print(F(" r"));
  Serial.print(e.row);
  Serial.print('c');
  Serial.print(e.col);
  Serial.print(' ');
  Serial.print(e.action);
  Serial.print(F("   expected "));
  Serial.print(e.expected);
  Serial.print(F(" mm, measured "));
  Serial.print(e.measured);
  Serial.print(F(" mm, "));
  Serial.print(HOW_TEXT[e.how]);
  if (e.action == 'L' || e.action == 'R' || e.action == 'U') {
    float countsPerDegree = PI * WHEEL_SPACING_MM * COUNTS_PER_MM / 360.0;
    Serial.print(F(", turn off by "));
    Serial.print(e.turnError / countsPerDegree, 1);
    Serial.print(F(" deg"));
  }
  Serial.println();
}

void printLog() {
  if (EEPROM.read(0) != LOG_MAGIC) {
    Serial.println(F("no run logged yet"));
    return;
  }
  uint8_t count = EEPROM.read(1);
  Serial.println(F("--- last maze run ---"));
  for (int i = 0; i < count; i++) {
    LogEntry e;
    EEPROM.get(LOG_HEADER + i * sizeof(LogEntry), e);
    printEntry(e);
  }
  uint8_t code = EEPROM.read(2);
  Serial.print(F("stopped: "));
  Serial.print(code <= STOP_DONE ? STOP_TEXT[code] : "unknown");
  uint8_t before = EEPROM.read(3);
  if (before > 0) {
    Serial.print(F(" (before event "));
    Serial.print(before);
    Serial.print(')');
  }
  Serial.println();
  Serial.println(F("send any key to print again"));
}

long degreesToCounts(float degrees) {
  return degrees / 360.0 * PI * WHEEL_SPACING_MM * COUNTS_PER_MM;
}

float travelledMm() {
  long l, r;
  readCounts(l, r);
  return (l + r) / 2.0 / COUNTS_PER_MM + segmentOffset;
}

void sweep(int dir, float degrees) {
  long target = degreesToCounts(degrees);
  resetCounts();
  setMotors(-dir * SWEEP_SPEED, dir * SWEEP_SPEED);
  unsigned long start = millis();
  long l = 0, r = 0;
  while ((abs(l) + abs(r)) / 2 < target && millis() - start < 5000) {
    qtr.calibrate();
    readCounts(l, r);
  }
  stopMotors();
  delay(200);
}

bool lineSeen() {
  for (int i = 0; i < SensorCount; i++) {
    if (sensorValues[i] > LINE_SEEN) return true;
  }
  return false;
}

// Index 0 is sensor 1. Outer means the two sensors at that edge of the robot.
bool sideBlack(bool left) {
  bool lowSide = left == SENSOR_1_ON_LEFT;
  int a = lowSide ? 0 : SensorCount - 1;
  int b = lowSide ? 1 : SensorCount - 2;
  return sensorValues[a] > BLACK || sensorValues[b] > BLACK;
}

bool centreBlack() {
  return sensorValues[3] > BLACK || sensorValues[4] > BLACK;
}

bool branchSeen(uint8_t open) {
  if (!centreBlack()) return false;
  if ((open & OPEN_LEFT) && sideBlack(true)) return true;
  if ((open & OPEN_RIGHT) && sideBlack(false)) return true;
  return false;
}

// Turns on the spot towards the side the line was last seen. Does not reset
// the encoder counts, so the distance along the route is kept.
bool findLine() {
  int dir = lastError < 0 ? 1 : -1;
  long limit = degreesToCounts(PIVOT_MAX_DEG);
  long l0, r0, l, r;
  readCounts(l0, r0);
  setMotors(-dir * PIVOT_SPEED, dir * PIVOT_SPEED);
  while (true) {
    qtr.readLineBlack(sensorValues);
    if (lineSeen()) return true;
    readCounts(l, r);
    if ((abs(l - l0) + abs(r - r0)) / 2 >= limit) break;
  }
  stopMotors();
  return false;
}

// Drives straight at line speed for mm, keeping both wheels level.
// Starts from whatever the motors are doing, so there is no stop first.
void driveStraight(float mm, int speed, bool stopAtEnd) {
  resetCounts();
  long l = 0, r = 0;
  while ((l + r) / 2.0 / COUNTS_PER_MM < mm) {
    readCounts(l, r);
    int correction = l - r;
    setMotors(speed - correction, speed + correction);
  }
  if (stopAtEnd) {
    stopMotors();
    delay(moveSettleMs);
  }
}

// Drives straight until any sensor sees the line and leaves the motors
// running. Returns the distance driven, or -1 if capMm is reached first.
float driveUntilLine(float capMm) {
  resetCounts();
  long l = 0, r = 0;
  while (true) {
    qtr.readLineBlack(sensorValues);
    readCounts(l, r);
    float mm = (l + r) / 2.0 / COUNTS_PER_MM;
    if (lineSeen()) return mm;
    if (mm > capMm) break;
    int correction = l - r;
    setMotors(GAP_SPEED - correction, GAP_SPEED + correction);
  }
  stopMotors();
  return -1;
}

void followStep(uint16_t position, int speed) {
  int error = (int)position - 3500;
  if (!SENSOR_1_ON_LEFT) error = -error;
  int correction = KP * error + KD * (error - lastError);
  lastError = error;
  int left = speed + correction;
  int right = speed - correction;
  int over = max(left, right) - (speed + WHEEL_HEADROOM);
  if (over > 0) {
    left -= over;
    right -= over;
  }
  setMotors(left, right);
}

void turnFor(char action) {
  if (action == 'L') turnLeft(90, TURN_SPEED_MAZE);
  else if (action == 'R') turnRight(90, TURN_SPEED_MAZE);
  else if (action == 'U') turnLeft(180, TURN_SPEED_MAZE);
}

LogEntry pending;

void prepareEntry(int n, const MazeEvent &e, float expected, float measured, How how) {
  pending.event = n;
  pending.row = e.row;
  pending.col = e.col;
  pending.action = e.action;
  pending.how = how;
  pending.expected = expected;
  pending.measured = measured;
  pending.turnError = 0;
}

// Straight through a junction or gap keeps driving; everything else stops
// on the cell centre to turn.
bool keepsMoving(const MazeEvent &e) {
  return e.action == 'S' && (e.type == EV_JUNCTION || e.type == EV_GAP);
}

// Follows the line to the event and brings the axle to its cell centre.
// The trigger point is where the line sensor reaches the event: the branch
// or line end for junctions and dead ends, the start of the gap for gaps.
bool reachEvent(int n, const MazeEvent &e) {
  float centre = e.cells * CELL_MM;
  float lead = e.type == EV_GAP ? CELL_MM / 2 + SENSOR_TO_AXLE_MM : SENSOR_TO_AXLE_MM;
  float trigger = centre - lead;
  bool usesBranch = e.type == EV_JUNCTION || e.type == EV_UTURN;
  float window = min(WINDOW_MM + WINDOW_PER_MM * centre, WINDOW_MAX_MM);
  float windowStart = trigger - window;
  if (e.lastCorner > 0) {
    float afterCorner = e.lastCorner * CELL_MM - SENSOR_TO_AXLE_MM + CORNER_MARGIN_MM;
    windowStart = max(windowStart, afterCorner);
  }
  float toCentre = 0;
  How how;

  while (true) {
    uint16_t position = qtr.readLineBlack(sensorValues);
    float d = travelledMm();
    bool inWindow = d >= windowStart;

    if (!lineSeen()) {
      if (inWindow && d >= LINE_END_MIN_MM) {
        how = HOW_LINE_END;
        toCentre = lead;
        break;
      }
      if (!findLine()) {
        stopCode = STOP_LOST;
        return false;
      }
      continue;
    }

    if (usesBranch && inWindow && branchSeen(e.open)) {
      how = HOW_BRANCH;
      toCentre = lead;
      break;
    }

    if (d > trigger + window) {
      if (usesBranch) {
        how = HOW_DISTANCE;
        toCentre = max(centre - d, 0.0f);
        break;
      }
      if (d > centre + CELL_MM) {
        stopCode = STOP_PAST;
        return false;
      }
    }

    followStep(position, d < windowStart - SLOW_DOWN_MM ? FAST_SPEED : SLOW_SPEED);
  }

  float measured = travelledMm();
  int speed = e.type == EV_GAP ? GAP_SPEED : SLOW_SPEED;
  driveStraight(toCentre, speed, !keepsMoving(e));
  prepareEntry(n, e, trigger, measured, how);
  return true;
}

bool handleEvent(int n, const MazeEvent &e) {
  segmentOffset = 0;
  if (e.type != EV_END) {
    turnFor(e.action);
    if (e.action != 'S') pending.turnError = lastMoveError;
  }
  logEvent(pending);
  printEntry(pending);
  if (e.type == EV_END) return true;

  if (e.type == EV_GAP) {
    float found = driveUntilLine(GAP_CAP_MM);
    if (found < 0) {
      stopCode = STOP_GAP;
      return false;
    }
    segmentOffset = found;
  }

  resetCounts();
  lastError = 0;
  return true;
}

void setup() {
  robotBegin();
  Serial.begin(115200);

  // Plugged into a computer: only print the log. On the powerbank USB is
  // never configured, so the robot drives.
  unsigned long t = millis();
  while (millis() - t < 2000) {
    if (USBDevice.configured()) {
      logMode = true;
      return;
    }
  }

  moveSettleMs = 150;
  logStart();
  if (!mazeLoad() || !mazeCheck() || !routeCheck()) {
    logStop(STOP_MAP, 0);
    return;
  }
  eventCount = buildEvents(events, MAX_EVENTS);

  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, SensorCount);

  delay(1000);

  // Placed facing along the start cell's line, so the start turn is already done
  sweep(1, 45);
  sweep(-1, 90);
  sweep(1, 45);
  delay(200);
  resetCounts();

  int last = min(MAX_EVENT, eventCount);
  for (int i = 1; i < last; i++) {
    stopCode = STOP_NONE;
    if (!reachEvent(i + 1, events[i]) || !handleEvent(i + 1, events[i])) {
      stopMotors();
      logStop(stopCode, i + 1);
      return;
    }
  }
  stopMotors();
  logStop(last == eventCount ? STOP_DONE : STOP_MAX, 0);
}

void loop() {
  static bool shown = false;
  if (!logMode) return;

  if (!Serial) {
    shown = false;
    return;
  }
  if (!shown) {
    delay(500);
    printLog();
    shown = true;
  }
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    printLog();
  }
}
