# Service_Robotics

Maze robot for TNSN01 on an Arduino Leonardo, built with PlatformIO.
Each program has its own environment in `platformio.ini`; pick it in the
PlatformIO status bar before uploading.

## Layout

- `src/maze_run.cpp`: the competition program (default environment `maze_run`).
  On a powerbank it drives the route; plugged into a computer it prints the
  log of the last run when the Serial Monitor is opened.
- `src/calibration/`: test programs for each part (`motor_test`, `stop`,
  `encoders`, `straight`, `spin`, `square`, `line_sensor`, `line_end`, `ultrasonic`, `pickup`, `carousel_link`, `maze_check`).
- `src/archive/`: older programs kept for reference (`drive_line`).
- `src/Algo/`: maze navigation class, work in progress.
- `lib/robot/`: motor and encoder code, pins and wheel measurements.
- `lib/maze/`: the maze map, route and event list (see its README).
