# Phase C, Day 35: corridor (corridor_v1)

World: two 50 m x 0.3 m x 4 m parallel walls, 6 m apart, drone spawned inside at world (1,1).
Route: `maps/path_corridor_run.json` (0 to 30 m along the corridor and back, z = 3 m).
Geofence: x -3..38, y -0.5..2.5, z_max 5 (`tools/gt_geofence.py`, re-arms after landing).

## Result (bag `corridor_hover_c`, single clean hover flight, recorder started before takeoff)

| | |
|---|---|
| SLAM horizontal error, mean / RMSE / max | 3.63 / 4.18 / 7.39 m |
| SLAM error east / north (mean abs) | 3.63 / 0.02 m |
| SLAM vertical error, mean / max | 0.03 / 0.10 m |
| Truth position at 4 s after takeoff (map frame) | x = -4.4 m, y = -0.1 m |
| SLAM position at 4 s after takeoff | x = -0.2 m, y = 0.0 m |
| Geofence breach | x = -3.01, y = 0.92 (west limit) |
| Final landing point | 9.09 m behind takeoff (east -9.09, north +0.17) |

## Timeline (seconds after leaving the ground)

| t (s) | truth x (m) | SLAM x (m) |
|---|---|---|
| 0 | -0.0 | 0.6 |
| 4 | -4.4 | -0.2 |
| 8 | -8.7 (z 0.4, landing) | -0.1 |
| 12+ | -9.1 (landed) | -0.0 |

## Findings

1. **Along-corridor motion is invisible to lidar SLAM.** Two parallel walls give no feature that changes with x, so FAST-LIO2 stays
   confident at the origin while the drone travels 9 m. Across-corridor (y) and height stay accurate (0.02 m, 0.03 m).
   The failure is silent: the estimate shows no sign of being wrong.
2. **The fence limits the flight, but landing does not stop the drift.** The fence tripped at x = -3.01 and PX4 landed, yet the
   drone came down about 6 m beyond the limit. PX4 lands using the same estimate that reports the drone as stationary, so nothing
   brakes the motion. In a degenerate world the fence margin has to include drift during landing.
3. **Cause of the initial westward push is unknown.** Not diagnosed; takeoff transient is a guess, not tested.

## Safety lessons

- Ground-truth fence must re-arm after landing (it stayed tripped after the first corridor flight, so a later flight ran unprotected).
- Record one clean flight per bag; start the recorder before takeoff and stop it with a single Ctrl+C (wait for `Recording stopped`).
- The route was never flown here: with no along-corridor feedback, no route in this world is safe with lidar-inertial SLAM alone.

Scores: `results/phaseC_scores.txt`. Earlier unfenced attempts: `results/phaseC_corridor_notes.md`.
