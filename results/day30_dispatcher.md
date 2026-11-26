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

## Route-following result and a new drift observation

Scores (bag started airborne, scored with GROUND_Z=0.1): mean 0.39 m, max 1.53 m from route,
min clearance 2.34 m. Plot: `results/plots/flown_voice_day30_b.png`.

The out leg matched earlier runs. The larger numbers come from the ~65 s hover at the far
end of the route (0, 11), where the drone really drifted ~1.2 m north while SLAM still
reported it on station; the return leg started from there and rejoined the route by (6, 10).
At that spot the lidar sees the wall to the south but open space to the north, the same
degeneracy as finding 5, now north-south. Earlier runs landed straight away and never
hovered there long enough to show it. Candidate fix (Phase C): add geometry north of the
goal, or keep long hovers out of open areas.
