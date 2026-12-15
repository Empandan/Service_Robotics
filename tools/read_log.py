"""Prints the log of the last maze run.

maze_run sends its EEPROM log as hex when the robot is plugged in. This reads
it from the serial port, or from a file holding the "log ..." line, and prints
it as text.

    python3 tools/read_log.py [port or file]

The port defaults to /dev/ttyACM0. Needs pyserial for reading a port.
"""
import re
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).parent.parent
LOG_MAGIC = 0x5B
LOG_HEADER = 4
ENTRY = struct.Struct("<BBBcBhhh")
MAX_CYLINDERS = 3

STOP_TEXT = [
    "run did not finish (power lost or reset?)",
    "maze map has errors",
    "line lost between events",
    "drove past the event",
    "no line after the gap",
    "reached MAX_EVENT",
    "route finished",
]
HOW_TEXT = ["branch seen", "line ended", "not seen, going by distance"]


def robot_constant(name):
    text = (ROOT / "lib/robot/robot.h").read_text()
    return float(re.search(rf"{name} = ([\d.]+)", text).group(1))


# Encoder counts per degree of a spin on the spot
COUNTS_PER_DEGREE = (robot_constant("WHEEL_SPACING_MM") / robot_constant("WHEEL_DIAMETER_MM")
                     * robot_constant("COUNTS_PER_TURN") / 360)


def read_port(port):
    import serial

    with serial.Serial(port, 115200, timeout=1) as s:
        time.sleep(2)
        s.reset_input_buffer()
        s.write(b"\n")
        end = time.time() + 10
        while time.time() < end:
            line = s.readline().decode(errors="replace").strip()
            if line.startswith("log "):
                return line
    sys.exit(f"no log from {port}")


def cell(row, col):
    return f"r{row}c{col}"


def entry_text(event, row, col, action, how, expected, measured, turn_error):
    if action == "c":
        return "    carousel did not answer"
    if action == "f":
        return f"    fetch found nothing at {cell(row, col)}"
    if action == "x":
        return f"heading for {cell(how // 10, how % 10)} from {cell(row, col)}"
    if action == "g":
        return (f"    PICKUP at {cell(row, col)} before event {event}: measured {measured} mm, "
                f"cell centre on the map at {expected} mm")
    if action == "p":
        reading = "no echo" if measured == 0 else f"{measured} mm"
        seen = (f"CYLINDER at {cell(turn_error // 10, turn_error % 10)}" if turn_error
                else "clear")
        return (f"    ping from {cell(row, col)} facing {'NESW'[how & 3]}: wall at {expected} mm, "
                f"measured {reading} -> {seen}")
    how_text = HOW_TEXT[how] if how < len(HOW_TEXT) else f"how {how}"
    text = (f"event {event} {cell(row, col)} {action}   expected {expected} mm, "
            f"measured {measured} mm, {how_text}")
    if action in "LRU":
        text += f", turn off by {turn_error / COUNTS_PER_DEGREE:.1f} deg"
    return text


def print_log(data):
    if len(data) < LOG_HEADER or data[0] != LOG_MAGIC:
        print("no run logged yet")
        return
    count, code, before = data[1], data[2], data[3]
    print("--- last maze run ---")
    seen = []
    for i in range(count):
        at = LOG_HEADER + i * ENTRY.size
        if at + ENTRY.size > len(data):
            print("(log full: later entries were not saved)")
            break
        fields = list(ENTRY.unpack_from(data, at))
        fields[3] = fields[3].decode(errors="replace")
        print(entry_text(*fields))
        event, row, col, action, how, expected, measured, turn_error = fields
        found = row * 10 + col if action == "g" else turn_error if action == "p" else 0
        if found and found not in seen:
            seen.append(found)
    print("cylinders seen:", " ".join(cell(c // 10, c % 10) for c in seen) or "none")
    stop = STOP_TEXT[code] if code < len(STOP_TEXT) else f"unknown ({code})"
    print("stopped:", stop + (f" (before event {before})" if before else ""))


def main():
    source = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    if Path(source).is_file() and not source.startswith("/dev/"):
        line = next(l for l in Path(source).read_text().splitlines() if l.startswith("log "))
    else:
        line = read_port(source)
    print_log(bytes.fromhex(line[4:].strip()))


if __name__ == "__main__":
    main()
