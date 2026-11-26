# Day 30: Voice command dispatcher (typed-command test)

`tools/voice_dispatcher.py` turns `/voice/command` into PX4 offboard actions (state machine:
IDLE, ARMING, HOLD, ROUTE, LANDING). Tested in `outdoor_v1b`, SLAM-only (GPS off), with
commands typed via `ros2 topic pub` (spoken commands follow on Day 31).

| # | Command | State | Result |
|---|---|---|---|
| 1 | go behind the wall | on ground | refused: take off first |
| 2 | take off | on ground | armed in 2 s, climbed to 3 m, held over home |
| 3 | go behind the wall | hovering at home | flew all 10 waypoints, held at the end |
| 4 | go past the rock | mid-route | refused: busy |
| 6 | go past the rock | 11 m from start | refused: go home first |
| 7 | go home | at route end | retraced the route backwards |
| 8 | hello | mid-route | ignored |
| 9 | land | mid-route (going home) | landed immediately, disarmed |

Route-following scores: `results/day30_scores.txt` (landing-vs-goal is not meaningful here,
the drone was told to land part-way home).

Fix after the test: a route now starts only within 1 m of that route's own first waypoint
(previously the takeoff point), so a second takeoff elsewhere can never send the drone
straight across the map to a route start.

Not yet tested: "stop" during a route (planned for the Day 31 voice flight).
