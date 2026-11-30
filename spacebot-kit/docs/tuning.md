# Tuning
Change one setting at a time, upload and run again. Settings are at the top of `code/08_mission/08_mission.ino`.
| What you see | Setting | Change |
|---|---|---|
| Slow to start or turn | SPEED_PERCENT | Raise by 10 |
| Drifts left | RIGHT_TRIM | Lower by 5 |
| Same junction counted twice | REARM_MAX_MS | Raise |
| Next junction not noticed | REARM_MAX_MS | Lower |
| Stops at thin white lines | JUNCTION_WINDOW_MS | Lower |
| Spin ends part-way | Turn speed in the junction row | Raise by 5 |
| Wheel turns backward | RIGHT_FORWARD_HIGH or LEFT_FORWARD_HIGH | Flip |
| Colour reported incorrectly | REFS table | Measure again with 04_colour_test |
