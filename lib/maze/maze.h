#pragma once

#include <Arduino.h>
#include "maze_map.h"

// Rows and columns are 1-based, row 1 at the top, column 1 on the left
enum Dir : uint8_t { NORTH, EAST, SOUTH, WEST };

const uint8_t OPEN_LEFT = 1;
const uint8_t OPEN_STRAIGHT = 2;
const uint8_t OPEN_RIGHT = 4;

// Looks on a cell: stop, turn to face that side, ping the ultrasonic sensor,
// then carry on. Written l, r, u in the route.
const uint8_t LOOK_LEFT = OPEN_LEFT;
const uint8_t LOOK_RIGHT = OPEN_RIGHT;
const uint8_t LOOK_BACK = 8;

struct RouteStep {
  uint8_t row;
  uint8_t col;
  char action;     // '?' if the route entry is malformed
  uint8_t looks;   // LOOK_* bits
};

// Parses MAZE_MAP into the wall table. Returns false if the map is malformed.
bool mazeLoad();

// Compares the parsed walls with EXPECTED_WALLS, checks every wall is seen
// from both sides and the border is closed except the exit. Prints problems.
bool mazeCheck();

uint8_t wallsAt(int r, int c);
bool hasWall(int r, int c, uint8_t dir);
bool neighbour(int r, int c, uint8_t dir, int *r2, int *c2);
uint8_t openSides(int r, int c, uint8_t heading);
int freeAhead(int r, int c, uint8_t heading);

uint8_t turnHeading(uint8_t heading, char action);

int routeLength();
RouteStep routeStep(int i);

// Replaces the route with a shortest one from r, c, facing heading, to
// toRow, toCol. From then on the functions above and buildEvents use it.
void planRoute(int r, int c, uint8_t heading, int toRow, int toCol);

// Drives the route on the map and checks every move goes through an opening.
// Prints problems and how many cells the route visits.
bool routeCheck();

void printMaze(int r, int c, uint8_t heading);

bool isGap(int r, int c);

// EV_LOOK is a cell that is only an event because the route looks from it.
// EV_CORNER is a corner. The robot stops on its centre and turns on the spot,
// so the ultrasonic looks straight down every leg of the route. Corners where
// there is nothing left to see are followed round on the line instead and
// are not events.
enum EventType : uint8_t { EV_START, EV_JUNCTION, EV_UTURN, EV_DEAD_END, EV_GAP, EV_END, EV_LOOK, EV_CORNER };

// A cell on the route where the robot must do more than follow the line.
// heading is the heading on arrival, open the sides open on arrival
// (OPEN_* bits) and cells the number of cell moves since the previous event.
// lastCorner is how many cells after the previous event the last corner
// before this event is, or 0 if the stretch has no corner, and corners how
// many it has. from is the route entry of the previous event. looks holds the LOOK_* bits of the sides to look down before
// leaving.
struct MazeEvent {
  uint8_t row;
  uint8_t col;
  uint8_t heading;
  uint8_t open;
  char action;
  uint8_t cells;
  uint8_t lastCorner;
  uint8_t corners;
  uint8_t from;
  EventType type;
  uint8_t looks;
};

const int MAX_EVENTS = 64;

// Walks the route and lists its events, starting with the start cell.
// Returns the number of events.
int buildEvents(MazeEvent *events, int maxEvents);
