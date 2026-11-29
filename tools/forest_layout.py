"""Tree layout for the forest_v1 world (world frame, metres). Shared by the world generator
and the geofence. 36 trunks on a jittered 4 m grid that leaves two clear 8 m lanes in each
direction (x = 1, 9 and y = 1, 9), i.e. an 8 m square route around map (0,0)-(8,8)."""
import random

LANES = (1.0, 9.0)                       # world x and y of the clear lanes
GRID = (-11, -7, -3, 5, 13, 17)          # >= 4 m from every lane before jitter


def trees(seed=34):
    rng = random.Random(seed)
    out = []
    for gx in GRID:
        for gy in GRID:
            x = gx + rng.uniform(-0.6, 0.6)
            y = gy + rng.uniform(-0.6, 0.6)
            r = rng.uniform(0.15, 0.30)
            h = rng.uniform(5.0, 8.0)
            out.append((round(x, 2), round(y, 2), round(r, 2), round(h, 1)))
    return out


TREES = trees()
