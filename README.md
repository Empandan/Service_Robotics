# Service_Robotics

Maze robot for TNSN01 on an Arduino Leonardo, built with PlatformIO.
Each program has its own environment in `platformio.ini`; pick it in the
PlatformIO status bar before uploading.

## Layout

- `src/maze_run.cpp`: the competition program (default environment `maze_run`).
  On a powerbank it drives the route; plugged into a computer it sends the
  log of the last run. `python3 tools/read_log.py` prints it.
- `src/calibration/`: test programs for each part (`motor_test`, `stop`,
  `encoders`, `straight`, `spin`, `square`, `line_sensor`, `line_end`, `ultrasonic`, `pickup`, `carousel_link`, `maze_check`).
- `src/baseline/`: the last version of `maze_run` that did a full run with three
  pickups (environment `maze_baseline`, commit aa1f9bf). It has its own copy
  of the maze library and prints its log as text in the Serial Monitor.
- `src/carousel/`: the program for the second Leonardo that turns the carousel.
- `src/archive/`: older programs kept for reference (`drive_line`, and the
  maze navigation class in `algo/`).
- `lib/robot/`: motor and encoder code, pins and wheel measurements.
- `lib/maze/`: the maze map, route and event list (see its README).
- `tools/`: route search, route drawing and the log reader, run on the computer.
- `docs/`: pictures of the routes.
