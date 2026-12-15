// Safe baseline: maze_run as of the first full run with three pickups.
// Corners all turn on the spot. Has the fixes for a pickup on an event cell
// with a look, and for a new route planned at that event. Upload the
// maze_baseline environment.
#include <Arduino.h>
#include <EEPROM.h>
#include <QTRSensors.h>
#include "carousel.h"
#include "maze.h"
#include "robot.h"
#include "sonar.h"

// The route is picked in maze_map.h next to this file (ROUTE_FULL or ROUTE_SEARCH)

// Stop after this event (1 = start). MAX_EVENTS drives the whole route.
const int MAX_EVENT = MAX_EVENTS;

// Ultrasonic cylinder detection. Measure SONAR_AHEAD_MM on the robot: from
// the wheel axle to the front of the sensor.
const float SONAR_AHEAD_MM = 127.5;
// Pings at stops are trusted up to this distance, enough for a cylinder three
// cells away. ROUTE_SEARCH needs that to see every cell.
const float SONAR_TRUST_MM = 1100.0;
// Calibration: log every ping at a stop, and leave corners out of the log to
// make room
const bool LOG_ALL_PINGS = true;
// A reading this much shorter than the wall on the map means something is
// in the way
const float DETECT_MARGIN_MM = 120.0;
const float CYLINDER_RADIUS_MM = 20.0;
const int MAX_CYLINDERS = 3;

// Pickup, distances from the wheel axle to the cylinder centre
const float PICKUP_TURN_MM = 240;  // when spinning
const float PICKUP_SEATED_MM = 95;   // in the carousel pocket
// Cylinders always stand on a cell centre. While following, a reading this
// close that puts something within PICKUP_SNAP_MM of a cell centre is one.
const int PICKUP_SEE_MM = 300;
const float PICKUP_SNAP_MM = 90;
const unsigned long PING_EVERY_MS = 60;
// Squaring up on the tape after the spin
const int ALIGN_SPEED = 90;
const int ALIGN_TOLERANCE = 150;  // line position units, 1000 per sensor
const unsigned long ALIGN_MS = 1500;
// No looking this close to a corner, the sonar may still face its wall
const float CORNER_BLIND_BEFORE_MM = 150;
const float CORNER_BLIND_AFTER_MM = 150;
// Largest wheel difference between pings, as a share of the distance, that
// still counts as driving straight
const float STRAIGHT_SHARE = 0.2;

const float SENSOR_TO_AXLE_MM = 111.5;
// Search window around the expected trigger point. It grows with segment
// length because corners make the measured distance come up short.
const float WINDOW_MM = 150.0;
const float WINDOW_PER_MM = 0.04;
const float WINDOW_MAX_MM = 300.0;
// The line is followed inside the corners, so each one shortens the stretch
const float CORNER_CUT_MM = 70.0;
// The window never opens before the sensor is this far past the last corner
const float CORNER_MARGIN_MM = 120.0;
const float GAP_CAP_MM = 450.0;

const bool SENSOR_1_ON_LEFT = false;
// Fast between events, slow for the last stretch before each one so
// branches, line ends and cell centres stay accurate, slower still across gaps
const int FAST_SPEED = 230;
const int SLOW_SPEED = 145;
const int GAP_SPEED = 130;
const int TURN_SPEED_MAZE = 150;
// Speed rises from START_SPEED by ACCEL per second after a stop
const int START_SPEED = 105;
const float ACCEL = 250.0;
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
float rampSpeed = START_SPEED;
unsigned long rampTime = 0;

enum StopCode : uint8_t { STOP_NONE, STOP_MAP, STOP_LOST, STOP_PAST, STOP_GAP, STOP_MAX, STOP_DONE };
const char *const STOP_TEXT[] = {
  "did not finish",
  "map errors",
  "line lost",
  "drove past",
  "gap: no line",
  "reached MAX_EVENT",
  "route finished",
};
StopCode stopCode = STOP_NONE;

enum How : uint8_t { HOW_BRANCH, HOW_LINE_END, HOW_DISTANCE };
const char *const HOW_TEXT[] = {"branch seen", "line ended", "by distance"};

// EEPROM log: magic, entry count, stop code, event it stopped before, then entries.
// Ping entries have action 'p': row and col are the robot's cell, how the
// heading it faced (NORTH..WEST), expected the distance to the wall on the
// map, measured the reading (0 = no echo) and turnError the cell where a
// cylinder was seen as row * 10 + col, or 0.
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

void printPing(const LogEntry &e) {
  Serial.print(F("    ping from r"));
  Serial.print(e.row);
  Serial.print('c');
  Serial.print(e.col);
  Serial.print(F(" facing "));
  Serial.print("NESW"[e.how & 3]);
  Serial.print(F(": wall at "));
  Serial.print(e.expected);
  Serial.print(F(" mm, measured "));
  if (e.measured == 0) {
    Serial.print(F("no echo"));
  } else {
    Serial.print(e.measured);
    Serial.print(F(" mm"));
  }
  if (e.turnError) {
    Serial.print(F(" -> CYLINDER at r"));
    Serial.print(e.turnError / 10);
    Serial.print('c');
    Serial.print(e.turnError % 10);
  } else {
    Serial.print(F(" -> clear"));
  }
  Serial.println();
}

void printEntry(const LogEntry &e) {
  if (e.action == 'c') {
    Serial.println(F("    no carousel answer"));
    return;
  }
  if (e.action == 'f') {
    Serial.print(F("    fetch: nothing at r"));
    Serial.print(e.row);
    Serial.print('c');
    Serial.println(e.col);
    return;
  }
  if (e.action == 'x') {
    Serial.print(F("heading for r"));
    Serial.print(e.how / 10);
    Serial.print('c');
    Serial.print(e.how % 10);
    Serial.print(F(" from r"));
    Serial.print(e.row);
    Serial.print('c');
    Serial.println(e.col);
    return;
  }
  if (e.action == 'g') {
    Serial.print(F("    PICKUP at r"));
    Serial.print(e.row);
    Serial.print('c');
    Serial.print(e.col);
    Serial.print(F(" before event "));
    Serial.print(e.event);
    Serial.print(F(": measured "));
    Serial.print(e.measured);
    Serial.print(F(" mm, map "));
    Serial.print(e.expected);
    Serial.println(F(" mm"));
    return;
  }
  if (e.action == 'p') {
    printPing(e);
    return;
  }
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
  Serial.println(F("--- last run ---"));
  int seen[MAX_CYLINDERS + 1];
  int seenCount = 0;
  for (int i = 0; i < count; i++) {
    LogEntry e;
    EEPROM.get(LOG_HEADER + i * sizeof(LogEntry), e);
    printEntry(e);
    int code = e.action == 'g' ? e.row * 10 + e.col : e.action == 'p' ? e.turnError : 0;
    if (!code) continue;
    bool known = false;
    for (int k = 0; k < seenCount; k++) known = known || seen[k] == code;
    if (!known && seenCount < MAX_CYLINDERS + 1) seen[seenCount++] = code;
  }
  Serial.print(F("cylinders seen: "));
  if (seenCount == 0) Serial.print(F("none"));
  for (int k = 0; k < seenCount; k++) {
    Serial.print('r');
    Serial.print(seen[k] / 10);
    Serial.print('c');
    Serial.print(seen[k] % 10);
    Serial.print(' ');
  }
  Serial.println();
  if ((int)(LOG_HEADER + (count + 1) * sizeof(LogEntry)) > (int)EEPROM.length()) {
    Serial.println(F("(log full)"));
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
  Serial.println(F("key: print again"));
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

int ramped(int target) {
  unsigned long now = micros();
  // Capped so a pause between moves does not count as speeding up
  float dt = min((now - rampTime) / 1e6, 0.02);
  rampTime = now;
  rampSpeed = min(rampSpeed + ACCEL * dt, (float)target);
  return rampSpeed;
}

void halt() {
  stopMotors();
  rampSpeed = START_SPEED;
}

// Drives straight at line speed for mm, keeping both wheels level.
// Starts from whatever the motors are doing, so there is no stop first.
void driveStraight(float mm, int speed, bool stopAtEnd) {
  resetCounts();
  long l = 0, r = 0;
  while ((l + r) / 2.0 / COUNTS_PER_MM < mm) {
    readCounts(l, r);
    int correction = l - r;
    int s = ramped(speed);
    setMotors(s - correction, s + correction);
  }
  if (stopAtEnd) {
    halt();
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
    int s = ramped(GAP_SPEED);
    setMotors(s - correction, s + correction);
  }
  stopMotors();
  return -1;
}

void followStep(uint16_t position, int speed) {
  int error = (int)position - 3500;
  if (!SENSOR_1_ON_LEFT) error = -error;
  int correction = KP * error + KD * (error - lastError);
  lastError = error;
  speed = ramped(speed);
  int left = speed + correction;
  int right = speed - correction;
  int over = max(left, right) - (speed + WHEEL_HEADROOM);
  if (over > 0) {
    left -= over;
    right -= over;
  }
  setMotors(left, right);
}

// Turns on the spot from one heading to another. Returns false if there was
// nothing to turn.
bool turnTo(uint8_t from, uint8_t to) {
  if (from != to) rampSpeed = START_SPEED;
  switch ((to - from + 4) % 4) {
    case 1: turnRight(90, TURN_SPEED_MAZE); return true;
    case 2: turnLeft(180, TURN_SPEED_MAZE); return true;
    case 3: turnLeft(90, TURN_SPEED_MAZE); return true;
    default: return false;
  }
}

// Cylinders seen so far, as row * 10 + col
int cylinders[MAX_CYLINDERS];
int cylinderCount = 0;

void cylinderSeen(int code) {
  for (int k = 0; k < cylinderCount; k++) {
    if (cylinders[k] == code) return;
  }
  if (cylinderCount < MAX_CYLINDERS) cylinders[cylinderCount++] = code;
  // TODO when the storage is built: fetch it (U-turn in the cell before,
  // reverse in, close the storage), and head for the exit once all three
  // are held.
}

// Pings along heading from the centre of cell r, c. A reading clearly
// shorter than the distance to the wall on the map is a cylinder. Returns
// the log entry for the ping.
LogEntry look(int n, int r, int c, uint8_t heading) {
  int free = freeAhead(r, c, heading);
  float wallMm = (free + 0.5) * CELL_MM - SONAR_AHEAD_MM;
  int mm = sonarMm();

  LogEntry p;
  p.event = n;
  p.row = r;
  p.col = c;
  p.action = 'p';
  p.how = heading;
  p.expected = wallMm;
  p.measured = mm;
  p.turnError = 0;

  float limit = min(wallMm, SONAR_TRUST_MM);
  // The reading is to the near side of the cylinder, which stands on a centre
  float at = mm + SONAR_AHEAD_MM + CYLINDER_RADIUS_MM;
  int k = lround(at / CELL_MM);
  if (free > 0 && mm > 0 && mm < limit - DETECT_MARGIN_MM && k >= 1 && k <= free &&
      abs(at - k * CELL_MM) < PICKUP_SNAP_MM) {
    for (int i = 0; i < k; i++) {
      int r2, c2;
      neighbour(r, c, heading, &r2, &c2);
      r = r2;
      c = c2;
    }
    p.turnError = r * 10 + c;
    cylinderSeen(p.turnError);
  }
  return p;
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

// Straight through a junction or gap with nothing to look at keeps driving;
// everything else stops on the cell centre.
bool keepsMoving(const MazeEvent &e) {
  return e.action == 'S' && e.looks == 0 && (e.type == EV_JUNCTION || e.type == EV_GAP);
}

int pickedUp = 0;
// Whether the cylinder the map knows about has been picked up
bool knownTaken = false;

bool nearCorner(const MazeEvent &e, float d) {
  float cut = 0;
  for (int j = 1; j < e.cells; j++) {
    if (routeStep(e.from + j).action == 'S') continue;
    float at = j * CELL_MM - cut;
    if (d > at - CORNER_BLIND_BEFORE_MM && d < at + CORNER_BLIND_AFTER_MM) return true;
    cut += CORNER_CUT_MM;
  }
  return false;
}

// Distance along the stretch to the centre of its cell j (1 = the first cell
// after the previous event)
float cellCentre(const MazeEvent &e, int j) {
  float cut = 0;
  for (int k = 1; k < j; k++) {
    if (routeStep(e.from + k).action != 'S') cut += CORNER_CUT_MM;
  }
  return j * CELL_MM - cut;
}

// The cell of the stretch whose centre a reading of mm points at, or 0 if it
// points at none. The sonar sees no further than the next corner.
int cylinderCell(const MazeEvent &e, float d, int mm) {
  if (mm <= 0 || mm > PICKUP_SEE_MM) return 0;
  float at = d + SONAR_AHEAD_MM + mm + CYLINDER_RADIUS_MM;
  for (int j = 1; j <= e.cells; j++) {
    float c = cellCentre(e, j);
    if (c <= d) continue;
    if (abs(at - c) < PICKUP_SNAP_MM) return j;
    if (routeStep(e.from + j).action != 'S') break;
  }
  return 0;
}

// Follows the line for mm and stops
void followFor(float mm) {
  resetCounts();
  lastError = 0;
  long l = 0, r = 0;
  while ((l + r) / 2.0 / COUNTS_PER_MM < mm) {
    followStep(qtr.readLineBlack(sensorValues), SLOW_SPEED);
    readCounts(l, r);
  }
  halt();
  delay(moveSettleMs);
}

// Turns on the spot until the tape is centred under the line sensor. With
// the axle on the tape too, that squares the robot up with the line.
void alignToLine() {
  unsigned long start = millis();
  int side = 0;
  while (millis() - start < ALIGN_MS) {
    int error = (int)qtr.readLineBlack(sensorValues) - 3500;
    if (!SENSOR_1_ON_LEFT) error = -error;
    if (!lineSeen() || abs(error) < ALIGN_TOLERANCE) break;
    // Stop once it has swung past the line
    int now = error > 0 ? 1 : -1;
    if (side && now != side) break;
    side = now;
    // A positive error is a line to the right
    setMotors(now * ALIGN_SPEED, -now * ALIGN_SPEED);
  }
  halt();
  delay(moveSettleMs);
}

// How far past the cylinder's cell centre the axle is after a pickup, along
// the way back. The ping at the wall ahead catches a cylinder pushed back.
float seated = PICKUP_SEATED_MM;

// Spins round and backs the cylinder into the carousel. Leaves the robot
// facing back the way it came, seated short of the cylinder's cell centre.
// heading is the way it went in, expected the reading the map gives for the
// cell centre.
void pickUp(int n, int row, int col, uint8_t heading, float expected, int mm) {
  LogEntry entry = {(uint8_t)n, (uint8_t)row, (uint8_t)col, 'g', 0, (int16_t)expected, (int16_t)mm, 0};
  logEvent(entry);
  cylinderSeen(row * 10 + col);

  // Spin close to the cylinder so the blind reverse is short
  float away = SONAR_AHEAD_MM + mm + CYLINDER_RADIUS_MM;
  if (away > PICKUP_TURN_MM) followFor(away - PICKUP_TURN_MM);
  else if (away < PICKUP_TURN_MM) backward(PICKUP_TURN_MM - away, SLOW_SPEED);
  turnLeft(180, TURN_SPEED_MAZE);
  alignToLine();
  backward(PICKUP_TURN_MM - PICKUP_SEATED_MM, SLOW_SPEED);
  if (!carouselStep()) {
    LogEntry failed = {(uint8_t)n, (uint8_t)row, (uint8_t)col, 'c', 0, 0, 0, 0};
    logEvent(failed);
  }
  uint8_t back = turnHeading(heading, 'U');
  float wallMm = (freeAhead(row, col, back) + 0.5) * CELL_MM - SONAR_AHEAD_MM;
  int ahead = sonarMm();
  seated = ahead > 0 && wallMm < SONAR_TRUST_MM ? constrain(wallMm - ahead, 0, PICKUP_SEATED_MM) : PICKUP_SEATED_MM;

  pickedUp++;
  if (row == CYLINDER_ROW && col == CYLINDER_COL) knownTaken = true;
  lastError = 0;
  rampSpeed = START_SPEED;
}

// Set when the robot reaches an event facing other than e.heading, after a
// pickup on the event cell. aheadMm is how far along the way out the axle
// already is once it faces that way.
int8_t facing = -1;
float aheadMm = 0;

// Set once the way out has been planned, and again until its events are built
bool exiting = false;
bool newRoute = false;

// Turns from facing back after a pickup to the way out, given relative to the
// facing: straight on needs no turn, a U-turn a spin, left and right a quarter
// turn from the cell centre. Returns how far past the centre the axle then is.
float leaveCell(char turn) {
  if (turn == 'S') return seated;
  if (turn == 'U') {
    turnLeft(180, TURN_SPEED_MAZE);
    return -seated;
  }
  backward(seated, SLOW_SPEED);
  if (turn == 'L') turnLeft(90, TURN_SPEED_MAZE);
  else turnRight(90, TURN_SPEED_MAZE);
  return 0;
}

// Carries on along the route from cell j of the stretch
void afterPickup(const MazeEvent &e, int j) {
  char action = routeStep(e.from + j).action;
  bool corner = action == 'L' || action == 'R';

  if (j == e.cells) {
    // handleEvent turns from where the robot faces. Turning a corner or
    // looking down a side has to happen on the centre.
    bool centre = corner || e.looks;
    if (centre) backward(seated, SLOW_SPEED);
    facing = (e.heading + 2) % 4;
    aheadMm = centre ? 0 : action == 'U' ? seated : -seated;
    segmentOffset = cellCentre(e, j);
  } else {
    // The route's turns are for facing forward, the robot faces back
    char turn = action == 'S' ? 'U' : action == 'L' ? 'R' : 'L';
    // Followed round, a corner would have come in CORNER_CUT_MM shorter
    segmentOffset = cellCentre(e, j) + leaveCell(turn) - (corner ? CORNER_CUT_MM : 0);
  }
  resetCounts();
}

// Plans a route from the cell of the last pickup to toRow, toCol and sets off
// along it. heading is the way the robot went in to pick it up.
void headFor(int row, int col, uint8_t heading, int toRow, int toCol) {
  uint8_t back = turnHeading(heading, 'U');
  planRoute(row, col, back, toRow, toCol);
  exiting = toRow == START_ROW && toCol == START_COL;
  newRoute = true;
  // A pickup at the event it was planned from may have left these set
  facing = -1;
  aheadMm = 0;

  LogEntry entry = {0, (uint8_t)row, (uint8_t)col, 'x', (uint8_t)(toRow * 10 + toCol), 0, 0, 0};
  logEvent(entry);

  if (exiting && row == START_ROW && col == START_COL) {
    const char turns[] = {'S', 'R', 'U', 'L'};
    leaveCell(turns[(SOUTH - back + 4) % 4]);
    return;
  }
  segmentOffset = leaveCell(routeStep(0).action);
  if (isGap(row, col)) {
    float found = driveUntilLine(GAP_CAP_MM);
    if (found > 0) segmentOffset += found;
  }
  resetCounts();
}

// After a pickup: heads out once all are in, or straight for the one the map
// knows about once it is the last. Returns true if the route changed.
bool replan(int row, int col, uint8_t heading) {
  if (pickedUp == MAX_CYLINDERS) headFor(row, col, heading, START_ROW, START_COL);
  else if (pickedUp == MAX_CYLINDERS - 1 && !knownTaken) headFor(row, col, heading, CYLINDER_ROW, CYLINDER_COL);
  else return false;
  return true;
}

bool routeVisitsLater(const MazeEvent &e, int row, int col) {
  for (int i = e.from + e.cells + 1; i < routeLength(); i++) {
    RouteStep s = routeStep(i);
    if (s.row == row && s.col == col) return true;
  }
  return false;
}

// A ping from a stop saw a cylinder in a cell the route does not drive
// through. Drives down to it, confirming it with close pings, picks it up and
// comes back to where it stood, now facing the other way. Gives up and comes
// back if nothing turns up. start is how far past the cell centre it stood.
void fetch(int n, const MazeEvent &e, uint8_t dir, int code, float start) {
  int row = code / 10, col = code % 10;
  int k = abs(row - e.row) + abs(col - e.col);
  float target = k * CELL_MM;
  segmentOffset = start;
  resetCounts();
  lastError = 0;
  unsigned long lastPing = 0;
  int mm = 0;
  float d;
  // The cylinder is seen well before the spin point, so not seeing it by
  // then means it is not there
  while ((d = travelledMm()) < target - PICKUP_TURN_MM) {
    followStep(qtr.readLineBlack(sensorValues), SLOW_SPEED);
    if (millis() - lastPing < PING_EVERY_MS) continue;
    lastPing = millis();
    int p = sonarPing();
    if (p == 0 || p > PICKUP_SEE_MM || abs(d + SONAR_AHEAD_MM + p + CYLINDER_RADIUS_MM - target) >= PICKUP_SNAP_MM) continue;
    halt();
    delay(moveSettleMs);
    p = sonarMm();
    d = travelledMm();
    if (p > 0 && p <= PICKUP_SEE_MM && abs(d + SONAR_AHEAD_MM + p + CYLINDER_RADIUS_MM - target) < PICKUP_SNAP_MM) {
      mm = p;
      break;
    }
  }
  halt();
  delay(moveSettleMs);

  if (!mm) {
    LogEntry entry = {(uint8_t)n, (uint8_t)row, (uint8_t)col, 'f', 0, 0, 0, 0};
    logEvent(entry);
    turnLeft(180, TURN_SPEED_MAZE);
    followFor(d - start);
    return;
  }

  pickUp(n, row, col, dir, target - d - SONAR_AHEAD_MM - CYLINDER_RADIUS_MM, mm);
  if (replan(row, col, dir)) return;
  followFor(target - seated - start);
}

// Fetches the cylinder a stop ping saw, if the route will not pass it anyway.
// Returns true if the robot went, so it now faces the other way.
bool fetchIfOffRoute(int n, const MazeEvent &e, const LogEntry &p, uint8_t dir, float start) {
  if (!p.turnError || pickedUp >= MAX_CYLINDERS || exiting || isGap(e.row, e.col)) return false;
  int row = p.turnError / 10, col = p.turnError % 10;
  if (routeVisitsLater(e, row, col)) return false;
  int r = e.row, c = e.col;
  for (int k = 0; r != row || c != col; k++) {
    if (k == MAZE_ROWS || !neighbour(r, c, dir, &r, &c) || isGap(r, c)) return false;
  }
  fetch(n, e, dir, p.turnError, start);
  return true;
}

// Follows the line to the event and brings the axle to its cell centre.
// The trigger point is where the line sensor reaches the event: the branch
// or line end for junctions and dead ends, the start of the gap for gaps.
// A look on a plain stretch of line has nothing to see, so it goes by distance.
bool reachEvent(int n, const MazeEvent &e) {
  float cut = e.corners * CORNER_CUT_MM;
  float centre = e.cells * CELL_MM - cut;
  float lead = e.type == EV_GAP ? CELL_MM / 2 + SENSOR_TO_AXLE_MM : SENSOR_TO_AXLE_MM;
  float trigger = centre - lead;
  bool sideOpen = e.open & (OPEN_LEFT | OPEN_RIGHT);
  bool usesBranch = e.type == EV_JUNCTION || e.type == EV_UTURN || e.type == EV_CORNER ||
                    ((e.type == EV_LOOK || e.type == EV_END) && sideOpen);
  bool byDistance = e.type == EV_LOOK && !sideOpen;
  float window = min(WINDOW_MM + WINDOW_PER_MM * centre, WINDOW_MAX_MM);
  float windowStart = trigger - window;
  if (e.lastCorner > 0) {
    float afterCorner = cellCentre(e, e.lastCorner) - SENSOR_TO_AXLE_MM + CORNER_MARGIN_MM;
    windowStart = max(windowStart, afterCorner);
  }
  float toCentre = 0;
  How how;
  unsigned long lastPing = 0;
  long pingL = 0, pingR = 0;
  float lineEndMin = e.type == EV_GAP ? min(LINE_END_MIN_MM, trigger / 2) : LINE_END_MIN_MM;

  while (true) {
    uint16_t position = qtr.readLineBlack(sensorValues);
    float d = travelledMm();
    bool inWindow = d >= windowStart;

    if (pickedUp < MAX_CYLINDERS && millis() - lastPing >= PING_EVERY_MS) {
      lastPing = millis();
      long l, r;
      readCounts(l, r);
      bool straight = abs((l - pingL) - (r - pingR)) <= STRAIGHT_SHARE * abs((l - pingL) + (r - pingR)) / 2;
      pingL = l;
      pingR = r;
      if (straight && !nearCorner(e, d) && cylinderCell(e, d, sonarPing())) {
        halt();
        delay(moveSettleMs);
        int mm = sonarMm();
        int j = cylinderCell(e, travelledMm(), mm);
        if (j) {
          RouteStep cell = routeStep(e.from + j);
          pickUp(n, cell.row, cell.col, e.heading, cellCentre(e, j) - d - SONAR_AHEAD_MM - CYLINDER_RADIUS_MM, mm);
          if (replan(cell.row, cell.col, e.heading)) return true;
          afterPickup(e, j);
          if (j == e.cells) {
            how = HOW_DISTANCE;
            toCentre = 0;
            break;
          }
        }
        continue;
      }
    }

    if (!lineSeen()) {
      if (inWindow && d >= lineEndMin) {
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

    if (byDistance && d >= trigger) {
      how = HOW_DISTANCE;
      toCentre = max(centre - d, 0.0f);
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

// Looks and turns at the event, then sets up the next segment. Pings: ahead
// on arrival, down each look side, and ahead again after the turn. A robot
// going straight through stops for a single ping. A cylinder seen off the
// route is fetched there and then.
bool handleEvent(int n, const MazeEvent &e) {
  segmentOffset = aheadMm;
  LogEntry pings[5];
  int pingCount = 0;
  bool stopped = facing >= 0 || !keepsMoving(e);
  // Corners are too many to ping at, the legs either side are looked down
  // while driving
  bool pinging = e.type != EV_CORNER;
  float coast = 0;

  if (e.type != EV_END) {
    uint8_t heading = facing >= 0 ? facing : e.heading;
    if (stopped && pinging) {
      pings[pingCount] = look(n, e.row, e.col, heading);
      if (fetchIfOffRoute(n, e, pings[pingCount++], heading, 0)) heading = turnHeading(heading, 'U');
    }

    const uint8_t sides[] = {LOOK_LEFT, LOOK_RIGHT, LOOK_BACK};
    const char turns[] = {'L', 'R', 'U'};
    for (int i = 0; i < 3 && !newRoute; i++) {
      if (!(e.looks & sides[i])) continue;
      uint8_t to = turnHeading(e.heading, turns[i]);
      turnTo(heading, to);
      heading = to;
      pings[pingCount] = look(n, e.row, e.col, heading);
      if (fetchIfOffRoute(n, e, pings[pingCount++], heading, 0)) heading = turnHeading(heading, 'U');
    }

    // Looking first and then carrying on round in the same direction
    // replaces turning back and turning again, e.g. look right + U-turn
    // is two right turns
    uint8_t out = turnHeading(e.heading, e.action);
    if (!newRoute && (turnTo(heading, out) || e.looks)) pending.turnError = lastMoveError;

    if (newRoute) {
    } else if (!stopped) {
      // Stand still for the ping, readings taken on the move are unreliable.
      // The distance coasted is added to the next segment below.
      resetCounts();
      halt();
      delay(moveSettleMs);
      long l, r;
      readCounts(l, r);
      coast = (l + r) / 2.0 / COUNTS_PER_MM;
      pings[pingCount] = look(n, e.row, e.col, out);
      if (fetchIfOffRoute(n, e, pings[pingCount++], out, coast)) turnLeft(180, TURN_SPEED_MAZE);
    } else if (out != e.heading && pinging) {
      pings[pingCount] = look(n, e.row, e.col, out);
      if (fetchIfOffRoute(n, e, pings[pingCount++], out, 0)) turnLeft(180, TURN_SPEED_MAZE);
    }
  }

  if (!LOG_ALL_PINGS || e.type != EV_CORNER) logEvent(pending);
  printEntry(pending);
  for (int i = 0; i < pingCount; i++) {
    if (LOG_ALL_PINGS || pings[i].turnError) logEvent(pings[i]);
    printEntry(pings[i]);
  }
  if (e.type == EV_END || newRoute) return true;

  if (!stopped) segmentOffset = coast;

  if (e.type == EV_GAP) {
    float found = driveUntilLine(GAP_CAP_MM);
    if (found < 0) {
      stopCode = STOP_GAP;
      return false;
    }
    segmentOffset += found;
  }

  facing = -1;
  aheadMm = 0;
  resetCounts();
  lastError = 0;
  return true;
}

void setup() {
  robotBegin();
  sonarBegin();
  carouselBegin();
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
  // The map and route are checked by the maze_check program, not here
  if (!mazeLoad()) {
    logStop(STOP_MAP, 0);
    return;
  }
  eventCount = buildEvents(events, MAX_EVENTS);

  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, SensorCount);

  delay(1000);

  while (!carouselReady()) {}
  // Line up an opening for the first cylinder
  if (!carouselStep()) {
    LogEntry failed = {1, START_ROW, START_COL, 'c', 0, 0, 0, 0};
    logEvent(failed);
  }

  // Placed facing along the start cell's line, so the start turn is already done
  sweep(1, 45);
  sweep(-1, 90);
  sweep(1, 45);
  delay(200);
  LogEntry startPing = look(1, START_ROW, START_COL, turnHeading(NORTH, events[0].action));
  logEvent(startPing);
  resetCounts();

  int last = min(MAX_EVENT, eventCount);
  for (int i = 1; i < last; i++) {
    stopCode = STOP_NONE;
    bool reached = reachEvent(i + 1, events[i]);
    if (reached && newRoute) {
      newRoute = false;
      eventCount = buildEvents(events, MAX_EVENTS);
      last = eventCount;
      i = 0;
      continue;
    }
    if (!reached || !handleEvent(i + 1, events[i])) {
      stopMotors();
      logStop(stopCode, i + 1);
      return;
    }
    if (newRoute) {
      newRoute = false;
      eventCount = buildEvents(events, MAX_EVENTS);
      last = eventCount;
      i = 0;
      continue;
    }
    if (exiting && events[i].type == EV_END) {
      // The only way in is from the west, so this is a right turn to face the
      // exit
      turnTo(events[i].heading, SOUTH);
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
