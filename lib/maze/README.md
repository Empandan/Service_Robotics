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
- `ROUTE` is the planned full-coverage run: each entry is a cell and the action on
  leaving it (S straight, L left, R right, U U-turn, X stop).

Upload the `maze_check` environment (src/calibration) and open the Serial Monitor to run the checks
on the board.
