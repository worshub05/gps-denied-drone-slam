# Phase C, Days 32-33: Hover drift behind the wall, and the north-wall fix

## Observation (Day 30)
While hovering at the behind_wall goal (map (0, 11)) the drone drifted ~1.2 m north while
SLAM still reported it on station.

## Hypothesis
The wall south of the goal (`wall_1`) is 2 m tall, but the drone flies at 3 m. From the goal
the lidar mostly looks over it, and the east/west walls end well to the south, so there is
almost no vertical structure constraining north-south position: lidar degeneracy
(same mechanism as finding 5, which was east-west).

## Test
Same dispatcher flight in two worlds: take off, fly behind_wall, hover 120 s at the goal,
go home, land. SLAM-only (GPS off), normal sensor model, recorder started before takeoff.
- `outdoor_v1b`: original walled world
- `outdoor_v1c`: v1b + `wall_north` (14 m x 0.3 m x 4 m) at world y = 16, 4 m north of the goal

Hover window taken from the dispatcher's own status messages (`tools/eval_goal_hover.py`).

## Results (single run each)

| Hovering at the goal | v1b | v1c (north wall) |
|---|---|---|
| Hover time scored | 86 s | 130 s |
| True distance from goal, mean / max | 0.49 / 1.14 m | 0.09 / 0.18 m |
| Average offset (north) | +0.47 m | +0.08 m |
| SLAM error, mean / max | 0.49 / 0.77 m | 0.09 / 0.11 m |
| Route deviation (out + back), mean / max | 0.41 / 1.14 m | 0.07 / 0.30 m |
| Min clearance | 2.20 m | 2.20 m |

Plots: `results/plots/flown_goalhover_v1b.png`, `results/plots/flown_goalhover_v1c.png`.
Raw scores: `results/phaseC_scores.txt`.

## Conclusion
In v1b the drift equalled the SLAM error (0.49 m): PX4 held the drone where SLAM said it was,
and SLAM itself was wrong. One 4 m wall north of the goal cut SLAM error and drift ~5x, to
the usual ~0.1 m. Position accuracy is set by what the lidar can see in every direction,
not by distance flown or time. Obstacles lower than the flight height give little constraint.

Limitations: single run per world; the fix is a change to the scene, not to the algorithm.
