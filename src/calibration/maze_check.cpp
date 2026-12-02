#include <Arduino.h>
#include "maze.h"
#include "robot.h"

void setup() {
  robotBegin();
  Serial.begin(115200);
  while (!Serial) {}

  if (!mazeLoad()) {
    Serial.println(F("maze map is malformed"));
    return;
  }
  bool ok = mazeCheck();
  ok = routeCheck() && ok;
  Serial.println(ok ? F("maze ok") : F("maze has errors"));
  printMaze(START_ROW, START_COL, NORTH);
}

void loop() {}
