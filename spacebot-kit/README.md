# Spacebot Rover Kit

Code and notes for a line-following rover with an object-reading arm, built on an Arduino Nano. The student worksheet follows the same order as the folders below.
https://docs.google.com/document/d/1gzOZmvPOlycLE2lz935gsNGHn9SZdbbSCnHCQyKssi8/view?tab=t.0

## Folders

| Step | Folder | Purpose |
|---|---|---|
| 4 Maker Line | `code/01_line_sensor_test` | Print S1 to S5 |
| 5 Motors | `code/02_motor_test` | Turn each wheel, then both |
| 6 Ultrasonic | `code/03_ultrasonic_test` | Print distance in cm |
| 7 Colour | `code/04_colour_test` | Print R, G, B and the closest colour |
| 8 Servo | `code/05_servo_test` | Type an angle to move the arm |
| 10 All parts | `code/06_all_parts_test` | Every part together |
| 9 Simple line follow | `code/07_line_follow_basic` | Line following only |
| 10 Full mission | `code/08_mission` | Junctions, object task and colour reading |
| Challenge | `solutions/08_mission_dodge_red` | Dodge the red object |

## Use
1. Download the ZIP or run `git clone`.
2. Open a `.ino` file in the Arduino IDE. Board: Arduino Nano.
3. Upload with the battery disconnected, then connect the battery.

Notes are in `docs/`: `bom.md`, `safety.md`, `breadboard.md`, `wiring.md`, `tuning.md`.
