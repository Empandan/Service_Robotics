#pragma once

#include <Arduino.h>

// Copied from the course sheet "Final maze" (TNSN01).
// S = start and exit, C = cylinder, G = no line in this cell.
const char MAZE_MAP[] PROGMEM = R"(     1   2   3   4   5   6   7
   +---+---+---+---+---+---+---+
 1 |       |   |       |       |
   +   +   +   +   +---+---+   +
 2 |   |       |   |           |
   +   +---+   +   +   +---+---+
 3 |   |       |     G |       |
   +   +   +   +---+   +   +---+
 4 |   | C |     G     |       |
   +   +   +---+---+   +---+   +
 5 |   |   |               |   |
   +   +   +---+   +---+   +   +
 6 |               |       |   |
   +---+   +   +---+   +---+   +
 7 |       |     S |           |
   +---+---+---+   +---+---+---+
)";

const int MAZE_ROWS = 7;
const int MAZE_COLS = 7;
const float CELL_MM = 362.0;

// The robot enters the start cell from the exit opening, heading north
const int START_ROW = 7;
const int START_COL = 4;

const int GAP_COUNT = 2;
const uint8_t GAP_CELLS[GAP_COUNT][2] = {{4, 4}, {3, 5}};

const int CYLINDER_ROW = 4;
const int CYLINDER_COL = 2;

// Each entry is a cell (row, column) and the action on leaving it,
// relative to the current heading: S straight, L left, R right, U U-turn, X stop
const char ROUTE[] PROGMEM =
    "74L 73R 63R 64L 54L 53U 54R 64R 63S 62R 52S 42S 32U 42S 52S 62S 72R 71U "
    "72L 62L 61R 51S 41S 31S 21S 11R 12R 22L 23L 13U 23S 33S 43L 44S 45L 35L "
    "34R 24S 14R 15U 14L 24S 34L 35L 25R 26S 27L 17L 16U 17R 27R 26S 25L 35S "
    "45S 55L 56R 66R 65L 75L 76S 77L 67S 57S 47L 46R 36R 37X";

// Wall bits per cell, N = 1, E = 2, S = 4, W = 8. Used by mazeCheck()
// to catch a mistake when the map above is edited.
const uint8_t EXPECTED_WALLS[MAZE_ROWS][MAZE_COLS] PROGMEM = {
  {  9,  3, 11,  9,  7, 13,  3 },
  { 10, 12,  2, 10,  9,  5,  6 },
  { 10,  9,  2, 12,  2,  9,  7 },
  { 10, 10, 12,  5,  2, 12,  3 },
  { 10, 10, 13,  1,  4,  3, 10 },
  { 12,  0,  1,  6,  9,  6, 10 },
  { 13,  6, 12,  3, 12,  5,  6 },
};
