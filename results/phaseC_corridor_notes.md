# Phase C, Day 35: Corridor world (in progress)

World `corridor_v1`: two 50 m x 4 m walls 6 m apart, centred on the spawn, open at both ends
(`tools/make_corridor_world.py`). Route `maps/path_corridor_run.json`: 30 m out and back.
Dispatcher command "run the corridor"; fence limits for the corridor world.

## First attempt (bag `corridor_unfenced_runaway`, not a clean result)
- Flight 1: within ~10 s of takeoff the drone drifted ~4 m back along the corridor while SLAM
  still reported 0.0 m. The ground-truth fence tripped, killed the dispatcher, and PX4 landed it.
- The fence stayed tripped (it did not re-arm), so flight 2 had no safety net.
- Flight 2: the drone was in HOLD (the route was correctly refused: 3.2 m from its start).
  SLAM stayed near -3.3 m while the drone really flew east at ~3.5 m/s for 325 m, out of the
  corridor's open end. Vertical SLAM error stayed at 0.03 m.
- Reading: along the corridor FAST-LIO2 did not register the drone's motion, as expected for
  a degenerate scene. Not understood yet: why the drone accelerated while the estimate said it
  was stationary.

## Fixes made
- `tools/gt_geofence.py` now re-arms after the drone lands.

## Still to do
- Clean single-flight hover test in the corridor (the attempts `corridor_hover` and
  `corridor_hover_b` did not take off: the dispatcher never answered `take off`, cause unknown).
- Check that the dispatcher is attached (`ros2 topic info /voice/command` shows 2 subscribers)
  and watch `/voice/status` live before sending `take off`.
- Then the Phase C write-up and README update.
