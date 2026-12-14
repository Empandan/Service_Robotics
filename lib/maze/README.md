# Maze map

`maze_map.h` holds the final maze from the course sheet "Final maze" (TNSN01),
drawn as ASCII. It is the one place to fix the maze: `mazeLoad()` builds the wall
table from it at start-up.

- Rows 1-7 from the top, columns 1-7 from the left. Cells are written `r7c4`.
- Walls: `---` above or below a cell, `|` beside it. Wall bits are N = 1, E = 2, S = 4, W = 8.
- S = start and exit (same opening, south of r7c4), C = cylinder position on the sheet,
  G = cell with no tape line.
- `EXPECTED_WALLS` is a second copy of the walls as numbers. `mazeCheck()` compares
  the two, so a typo in the drawing shows up over Serial instead of on the track.
- Routes: each entry is a cell and the action on leaving it (S straight, L left,
  R right, U U-turn, X stop). Lower-case letters before the action are looks: stop,
  turn to face `l` left, `r` right or `u` back, ping the ultrasonic sensor, then
  carry on. `72rU` looks right from r7c2, then U-turns.
  - `ROUTE_FULL` drives into every cell.
  - `ROUTE_SEARCH` is the cylinder search. It drives through 40 cells and sees the
    other 9 with the ultrasonic sensor within 2 cells. `tools/search_route.py`
    found it as the shortest such route, and `tools/draw_route.py` draws it.
  - `ROUTE` picks the one the robot drives. Change it to compare them, or add your own.

The robot pings ahead when it stops at an event, down each look side, and ahead
again after turning. A reading clearly shorter than the distance to the wall on the
map means a cylinder is in the way (see the `SONAR_*` constants in `maze_run.cpp`).

Upload the `maze_check` environment (src/calibration) and open the Serial Monitor to run the checks
on the board.
