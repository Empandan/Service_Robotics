#include "maze.h"

const int MAP_LINES = 2 * MAZE_ROWS + 2;

static uint8_t walls[MAZE_ROWS][MAZE_COLS];
static int lineStart[MAP_LINES];
static int lineLength[MAP_LINES];

static char mapChar(int line, int x) {
  if (line < 0 || line >= MAP_LINES || x < 0 || x >= lineLength[line]) return ' ';
  return pgm_read_byte(&MAZE_MAP[lineStart[line] + x]);
}

// Map layout: line 2r holds row r, lines 2r - 1 and 2r + 1 its north and
// south walls. Column c spans x = 4c - 1 (west wall) to 4c + 3 (east wall).
static int cellX(int c) { return 4 * c + 1; }

bool mazeLoad() {
  int line = 0;
  int i = 0;
  lineStart[0] = 0;
  while (true) {
    char ch = pgm_read_byte(&MAZE_MAP[i]);
    if (ch == '\0') break;
    if (ch == '\n') {
      lineLength[line] = i - lineStart[line];
      line++;
      if (line >= MAP_LINES) break;
      lineStart[line] = i + 1;
    }
    i++;
  }
  if (line < MAP_LINES) return false;

  for (int r = 1; r <= MAZE_ROWS; r++) {
    for (int c = 1; c <= MAZE_COLS; c++) {
      uint8_t w = 0;
      if (mapChar(2 * r - 1, cellX(c)) == '-') w |= 1 << NORTH;
      if (mapChar(2 * r, cellX(c) + 2) == '|') w |= 1 << EAST;
      if (mapChar(2 * r + 1, cellX(c)) == '-') w |= 1 << SOUTH;
      if (mapChar(2 * r, cellX(c) - 2) == '|') w |= 1 << WEST;
      walls[r - 1][c - 1] = w;
    }
  }
  return true;
}

static bool inside(int r, int c) {
  return r >= 1 && r <= MAZE_ROWS && c >= 1 && c <= MAZE_COLS;
}

uint8_t wallsAt(int r, int c) {
  if (!inside(r, c)) return 0xF;
  return walls[r - 1][c - 1];
}

bool hasWall(int r, int c, uint8_t dir) {
  return wallsAt(r, c) & (1 << dir);
}

bool neighbour(int r, int c, uint8_t dir, int *r2, int *c2) {
  const int dr[] = {-1, 0, 1, 0};
  const int dc[] = {0, 1, 0, -1};
  *r2 = r + dr[dir];
  *c2 = c + dc[dir];
  return inside(*r2, *c2);
}

uint8_t turnHeading(uint8_t heading, char action) {
  switch (action) {
    case 'L': return (heading + 3) % 4;
    case 'R': return (heading + 1) % 4;
    case 'U': return (heading + 2) % 4;
    default: return heading;
  }
}

uint8_t openSides(int r, int c, uint8_t heading) {
  uint8_t open = 0;
  if (!hasWall(r, c, turnHeading(heading, 'L'))) open |= OPEN_LEFT;
  if (!hasWall(r, c, heading)) open |= OPEN_STRAIGHT;
  if (!hasWall(r, c, turnHeading(heading, 'R'))) open |= OPEN_RIGHT;
  return open;
}

int freeAhead(int r, int c, uint8_t heading) {
  int n = 0;
  int r2, c2;
  while (!hasWall(r, c, heading) && neighbour(r, c, heading, &r2, &c2)) {
    r = r2;
    c = c2;
    n++;
  }
  return n;
}

static void printCell(int r, int c) {
  Serial.print('r');
  Serial.print(r);
  Serial.print('c');
  Serial.print(c);
}

bool mazeCheck() {
  bool ok = true;
  for (int r = 1; r <= MAZE_ROWS; r++) {
    for (int c = 1; c <= MAZE_COLS; c++) {
      uint8_t expected = pgm_read_byte(&EXPECTED_WALLS[r - 1][c - 1]);
      if (wallsAt(r, c) != expected) {
        Serial.print(F("wall mismatch at "));
        printCell(r, c);
        Serial.print(F(": map "));
        Serial.print(wallsAt(r, c));
        Serial.print(F(", expected "));
        Serial.println(expected);
        ok = false;
      }

      for (uint8_t d = NORTH; d <= WEST; d++) {
        int r2, c2;
        bool exit = r == START_ROW && c == START_COL && d == SOUTH;
        if (neighbour(r, c, d, &r2, &c2)) {
          if (hasWall(r, c, d) != hasWall(r2, c2, (d + 2) % 4)) {
            Serial.print(F("wall seen from one side only at "));
            printCell(r, c);
            Serial.println();
            ok = false;
          }
        } else if (!hasWall(r, c, d) && !exit) {
          Serial.print(F("hole in the border at "));
          printCell(r, c);
          Serial.println();
          ok = false;
        }
      }
    }
  }
  return ok;
}

// Route entries are separated by spaces and can differ in length:
// row, column, any look letters, then the action.
static bool isSpace(char ch) { return ch == ' ' || ch == '\n' || ch == '\t'; }

// Position of the first character of entry i, or -1 if there is no entry i
static int entryStart(int i) {
  int n = -1;
  bool inEntry = false;
  for (int pos = 0;; pos++) {
    char ch = pgm_read_byte(&ROUTE[pos]);
    if (ch == '\0') return -1;
    if (!isSpace(ch) && !inEntry) {
      n++;
      if (n == i) return pos;
    }
    inEntry = !isSpace(ch);
  }
}

// A route planned on the way, to the last cylinder or out
static RouteStep planned[MAZE_ROWS * MAZE_COLS];
static int plannedCount = 0;
static uint8_t plannedHeading;

void planRoute(int r, int c, uint8_t heading, int toRow, int toCol) {
  // Cell moves to the target from every cell, filled breadth first
  uint8_t dist[MAZE_ROWS][MAZE_COLS];
  uint8_t queue[MAZE_ROWS * MAZE_COLS];
  memset(dist, 255, sizeof(dist));
  int head = 0, tail = 0, r2, c2;
  dist[toRow - 1][toCol - 1] = 0;
  queue[tail++] = (toRow - 1) * MAZE_COLS + toCol - 1;
  while (head < tail) {
    int y = queue[head] / MAZE_COLS + 1;
    int x = queue[head] % MAZE_COLS + 1;
    head++;
    for (uint8_t d = NORTH; d <= WEST; d++) {
      if (hasWall(y, x, d) || !neighbour(y, x, d, &r2, &c2)) continue;
      if (dist[r2 - 1][c2 - 1] != 255) continue;
      dist[r2 - 1][c2 - 1] = dist[y - 1][x - 1] + 1;
      queue[tail++] = (r2 - 1) * MAZE_COLS + c2 - 1;
    }
  }

  plannedHeading = heading;
  int n = 0;
  while ((r != toRow || c != toCol) && n < MAZE_ROWS * MAZE_COLS - 1) {
    // Straight on first, so there are as few turns as possible
    const char actions[] = {'S', 'L', 'R', 'U'};
    char action = 'U';
    for (int i = 0; i < 4; i++) {
      uint8_t d = turnHeading(heading, actions[i]);
      if (hasWall(r, c, d) || !neighbour(r, c, d, &r2, &c2)) continue;
      if (dist[r2 - 1][c2 - 1] != dist[r - 1][c - 1] - 1) continue;
      action = actions[i];
      break;
    }
    planned[n++] = {(uint8_t)r, (uint8_t)c, action, 0};
    heading = turnHeading(heading, action);
    neighbour(r, c, heading, &r2, &c2);
    r = r2;
    c = c2;
  }
  planned[n++] = {(uint8_t)r, (uint8_t)c, 'X', 0};
  plannedCount = n;
}

int routeLength() {
  if (plannedCount) return plannedCount;
  int n = 0;
  while (entryStart(n) >= 0) n++;
  return n;
}

RouteStep routeStep(int i) {
  RouteStep s = {0, 0, '?', 0};
  if (plannedCount) return i < plannedCount ? planned[i] : s;
  int pos = entryStart(i);
  if (pos < 0) return s;

  char entry[8];
  int len = 0;
  while (true) {
    char ch = pgm_read_byte(&ROUTE[pos + len]);
    if (ch == '\0' || isSpace(ch)) break;
    if (len == (int)sizeof(entry)) return s;
    entry[len++] = ch;
  }
  if (len < 3) return s;

  for (int k = 2; k < len - 1; k++) {
    if (entry[k] == 'l') s.looks |= LOOK_LEFT;
    else if (entry[k] == 'r') s.looks |= LOOK_RIGHT;
    else if (entry[k] == 'u') s.looks |= LOOK_BACK;
    else return s;
  }
  char action = entry[len - 1];
  if (action != 'S' && action != 'L' && action != 'R' && action != 'U' && action != 'X') return s;

  s.row = entry[0] - '0';
  s.col = entry[1] - '0';
  s.action = action;
  return s;
}

bool routeCheck() {
  int r = START_ROW;
  int c = START_COL;
  uint8_t heading = NORTH;
  uint8_t visited[MAZE_ROWS] = {0};
  int n = routeLength();
  int lookCells = 0;

  for (int i = 0; i < n; i++) {
    RouteStep s = routeStep(i);
    visited[r - 1] |= 1 << (c - 1);

    if (s.action == '?') {
      Serial.print(F("route entry "));
      Serial.print(i);
      Serial.println(F(" is malformed (expected row, column, looks l/r/u, then S/L/R/U/X)"));
      return false;
    }
    if (s.looks) {
      if (i == 0) {
        Serial.println(F("looks on the start cell are not supported"));
        return false;
      }
      lookCells++;
    }

    if (s.row != r || s.col != c) {
      Serial.print(F("route step "));
      Serial.print(i);
      Serial.print(F(" says "));
      printCell(s.row, s.col);
      Serial.print(F(" but the robot is at "));
      printCell(r, c);
      Serial.println();
      return false;
    }

    if (s.action == 'X') {
      if (i != n - 1) {
        Serial.println(F("route has a stop before its end"));
        return false;
      }
      break;
    }

    heading = turnHeading(heading, s.action);
    int r2, c2;
    if (hasWall(r, c, heading) || !neighbour(r, c, heading, &r2, &c2)) {
      Serial.print(F("route step "));
      Serial.print(i);
      Serial.print(F(" drives into a wall at "));
      printCell(r, c);
      Serial.println();
      return false;
    }
    r = r2;
    c = c2;
  }

  if (routeStep(n - 1).action != 'X') {
    Serial.println(F("route does not end with X"));
    return false;
  }

  int count = 0;
  for (int row = 0; row < MAZE_ROWS; row++) {
    for (int col = 0; col < MAZE_COLS; col++) {
      if (visited[row] & (1 << col)) count++;
    }
  }
  Serial.print(F("route: "));
  Serial.print(n - 1);
  Serial.print(F(" moves, visits "));
  Serial.print(count);
  Serial.print(F(" of "));
  Serial.print(MAZE_ROWS * MAZE_COLS);
  Serial.print(F(" cells, looks from "));
  Serial.print(lookCells);
  Serial.println(F(" cells"));
  return true;
}

void printMaze(int r, int c, uint8_t heading) {
  const char markers[] = "^>v<";
  for (int line = 0; line < MAP_LINES; line++) {
    for (int x = 0; x < lineLength[line]; x++) {
      if (line == 2 * r && x == cellX(c)) {
        Serial.write(markers[heading]);
      } else {
        Serial.write(mapChar(line, x));
      }
    }
    Serial.println();
  }
}

bool isGap(int r, int c) {
  for (int i = 0; i < GAP_COUNT; i++) {
    if (GAP_CELLS[i][0] == r && GAP_CELLS[i][1] == c) return true;
  }
  return false;
}

static int countBits(uint8_t v) {
  int n = 0;
  while (v) {
    n += v & 1;
    v >>= 1;
  }
  return n;
}

// Whether the corner at route step i, leading into r2, c2, can be followed
// round on the line instead of stopping to spin. That is fine where the robot
// has already been, and on a planned route except the last corner before a
// cylinder. A corner next to a gap always spins: into one the sensor would
// land past the line, out of one the robot is still finding it. So does one
// just before a junction or look on the search route, so the robot arrives
// there straight and its pings go down the legs.
static bool smoothCorner(int i, int n, int r, int c, uint8_t heading, char action) {
  int r0, c0, r2, c2;
  neighbour(r, c, (heading + 2) % 4, &r0, &c0);
  neighbour(r, c, turnHeading(heading, action), &r2, &c2);
  if (isGap(r0, c0) || isGap(r2, c2)) return false;
  if (plannedCount) {
    RouteStep end = planned[n - 1];
    if (end.row == START_ROW && end.col == START_COL) return true;
    for (int k = i + 1; k < n - 1; k++) {
      if (planned[k].action != 'S') return true;
    }
    return false;
  }
  if (countBits(openSides(r2, c2, turnHeading(heading, action))) >= 2 || routeStep(i + 1).looks) return false;
  bool here = false, next = false;
  for (int k = 0; k < i; k++) {
    RouteStep s = routeStep(k);
    here = here || (s.row == r && s.col == c);
    next = next || (s.row == r2 && s.col == c2);
  }
  return here && next;
}

int buildEvents(MazeEvent *events, int maxEvents) {
  int r = plannedCount ? planned[0].row : START_ROW;
  int c = plannedCount ? planned[0].col : START_COL;
  uint8_t heading = plannedCount ? plannedHeading : NORTH;
  int cells = 0;
  int lastCorner = 0;
  int corners = 0;
  int count = 0;
  int from = 0;
  int n = routeLength();

  for (int i = 0; i < n && count < maxEvents; i++) {
    RouteStep s = routeStep(i);
    uint8_t open = openSides(r, c, heading);

    EventType type;
    bool isEvent = true;
    if (i == 0) type = EV_START;
    else if (s.action == 'X') type = EV_END;
    else if (isGap(r, c)) type = EV_GAP;
    else if (open == 0) type = EV_DEAD_END;
    else if (s.action == 'U') type = EV_UTURN;
    else if (countBits(open) >= 2) type = EV_JUNCTION;
    else if (s.looks) type = EV_LOOK;
    else if ((s.action == 'L' || s.action == 'R') && !smoothCorner(i, n, r, c, heading, s.action)) type = EV_CORNER;
    else isEvent = false;

    if (isEvent) {
      MazeEvent &e = events[count++];
      e.row = r;
      e.col = c;
      e.heading = heading;
      e.open = open;
      e.action = s.action;
      e.cells = cells;
      e.lastCorner = lastCorner;
      e.corners = corners;
      e.from = from;
      from = i;
      e.type = type;
      e.looks = s.looks;
      cells = 0;
      lastCorner = 0;
      corners = 0;
    } else if (s.action != 'S') {
      lastCorner = cells;
      corners++;
    }
    if (s.action == 'X') break;

    heading = turnHeading(heading, s.action);
    int r2, c2;
    neighbour(r, c, heading, &r2, &c2);
    r = r2;
    c = c2;
    cells++;
  }
  return count;
}
