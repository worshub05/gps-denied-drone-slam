# Phase C, Day 34: Forest world

World `forest_v1`: 36 tree trunks (radius 0.15-0.30 m, height 5-8 m) on a jittered 4 m grid,
no walls (`tools/forest_layout.py`, `tools/make_forest_world.py`). Two clear 8 m lanes in
each direction give an 8 m square route (`maps/path_forest_square.json`), at least 3.4 m from
every trunk.

Flight (voice dispatcher, typed commands, SLAM-only, normal sensor model, recorder started
before takeoff): take off, hover 60 s, "fly the square", hover 60 s, land.

## Results (single run)

| Whole flight | v1c (walled, Day 33) | forest_v1 |
|---|---|---|
| Airborne | 271 s, 55 m | 316 s, 40 m |
| SLAM horizontal error, mean / RMSE / max | 0.08 / 0.09 / 0.21 m | 0.05 / 0.06 / 0.20 m |
| SLAM vertical error, mean / max | 0.08 / 0.25 m | 0.01 / 0.19 m |
| Final SLAM error | 0.11 m | 0.05 m |
| Landed from takeoff | 0.12 m | 0.06 m |
| Route deviation, mean / max | 0.07 / 0.30 m | 0.05 / 0.32 m |

Plot: `results/plots/flown_forest_square_b.png`. Raw scores: `results/phaseC_scores.txt`.

## Conclusion
Many thin vertical trunks gave FAST-LIO2 structure in every direction, and SLAM accuracy
matched or beat the walled world (0.05 m mean error), with no walls at all. Consistent with
finding 9: accuracy depends on what the lidar can see around the drone.

Limitations: single run; the route stays in clear lanes 3.4 m or more from the trunks, so it
does not test flying between trees; the first recording attempt (`forest_square`) was lost
because the recorder was killed before closing the bag, so this is the repeat (`forest_square_b`).
