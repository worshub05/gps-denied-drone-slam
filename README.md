# GPS-Denied Drone Navigation with Lidar-Inertial SLAM

**Shubham Worlikar** · [LinkedIn](https://www.linkedin.com/in/shubham-worlikar-7a5b33279) · [GitHub](https://github.com/worshub05)

Autonomous quadrotor navigation without GPS, in simulation. A PX4 drone localises itself with
FAST-LIO2 (3D lidar + IMU), builds an obstacle map, plans a safe route with A*, and flies around
obstacles to a goal it cannot see from takeoff, with GPS and magnetometer disabled.

![Flight around the wall on SLAM alone](results/plots/day18_flown_behind_wall.png)

*Planned route (blue) and the drone's true flown path (red) around a wall, GPS off.
Black: mapped obstacles. Grey: 2 m safety margin.*

## Highlights

- **GPS-denied flight:** PX4's estimator (EKF2) fuses only the FAST-LIO2 pose for position,
  height and heading. GPS and magnetometer are switched off.
- **End-to-end navigation:** map, plan and fly to a goal behind a wall. The drone stayed within
  0.82 m of the planned route, never came closer than 2.06 m to an obstacle, and landed 0.49 m
  from the goal (single run).
- **Long flight on SLAM alone:** 0.32 m RMSE over about 155 m at 2 m/s, matching the same
  survey flown with GPS (0.31 m).
- **Stress-tested:** repeat runs, IMU/lidar noise and wind. Route following stayed within
  0.76 m of the plan in every test once the scene had enough geometry.
- **Measured, not eyeballed:** every result is scored against simulator ground truth with
  [evo](https://github.com/MichaelGrupp/evo), using airborne-only metrics.

**Stack:** ROS 2 Humble, PX4 v1.14.3 (SITL), Gazebo Classic 11, FAST-LIO2 (ROS 2 port),
Micro XRCE-DDS, Python (rclpy, NumPy, SciPy, Matplotlib), evo, Ubuntu 22.04 on WSL2.

## Architecture

```mermaid
flowchart LR
  subgraph SIM["Gazebo Classic + PX4 SITL"]
    LIDAR["16-beam 3D lidar"]
    IMU["IMU"]
    GT["Ground truth"]
  end
  LIDAR -- "/lidar3d/points" --> RELAY["Ring/time relay"]
  RELAY -- "/lidar3d/points_fastlio" --> FL["FAST-LIO2"]
  IMU -- "/iris/imu" --> FL
  FL -- "/Odometry" --> BR["Bridge<br/>FLU to FRD"]
  BR -- "/fmu/in/vehicle_visual_odometry" --> PX4["PX4 EKF2<br/>vision only, GPS off"]
  FL -- "/cloud_registered" --> MAP["Obstacle mapper<br/>2D grid + 2 m margin"]
  MAP --> PLAN["A* planner<br/>clearance preference"]
  PLAN -- "waypoints" --> FOL["Path follower<br/>2 m/s, corner hold"]
  FOL -- "/fmu/in/trajectory_setpoint" --> PX4
  GT --> EVAL["Evaluation<br/>evo + custom scripts"]
  FL --> EVAL
  GT --> FENCE["Ground-truth geofence<br/>sim-only safety net"]
```

## Results

### Localization accuracy (airborne only, vs ground truth)

| Run | Airborne path | RMSE | Max |
|-----|---------------|------|-----|
| PX4 estimator with GPS, square | 48 m | 0.104 m | 0.175 m |
| FAST-LIO2, bag replay, square | 28 m | 0.178 m | 0.414 m |
| FAST-LIO2 live, square, GPS flying the drone | 28 m | 0.170 m | 0.388 m |
| FAST-LIO2 live, survey pattern, GPS flying the drone | 155 m | 0.309 m | 0.700 m |
| **SLAM only (GPS off), square** | 28 m | **0.138 m** | 0.388 m |
| SLAM only, survey pattern, default speed | 175 m | 0.646 m | 1.333 m |
| **SLAM only, survey pattern, 2 m/s** | 155 m | **0.320 m** | 0.945 m |

Full method and per-run details: [results/week2_summary.md](results/week2_summary.md).

### Mapping and navigation

| Stage | Result |
|-------|--------|
| Obstacle map (from FAST-LIO2 point cloud) | all 6 objects found within ~0.2 m, no false obstacles |
| Planner, open route (`past_rock`) | 9.6 m, minimum planned clearance 3.42 m |
| Planner, around the wall (`behind_wall`) | 21.7 m, minimum planned clearance 2.40 m |
| Flight, `past_rock` (GPS off) | max 0.97 m from route, min real clearance 2.86 m, landed 1.13 m from goal |
| Flight, `behind_wall` (GPS off) | max 0.82 m from route, min real clearance 2.06 m, landed 0.49 m from goal, 44 s |
| Repeats, original world (4 runs) | mean deviation 0.56 m, max 0.82-2.54 m, min clearance 1.60-2.20 m, landed 0.49-2.69 m from goal |
| Repeats, with east/west walls (2 runs) | mean deviation 0.18 m, max 0.60-0.61 m, min clearance 2.28-2.34 m, landed 0.20-0.54 m from goal |

Details: [Day 15](results/day15_mapping.md), [Day 16](results/day16_planner.md),
[Day 17](results/day17_path_following.md), [Day 18](results/day18_demo.md).

### Robustness tests (post-v1.0)

| Test | Result |
|------|--------|
| Hover, original world (3 runs) | drifted east 0.24-3.92 m; one run passed 1 m after 164 s |
| Hover, east/west walls added (2 runs) | max drift 0.11 m and 0.17 m over 343 s and 402 s |
| Route, realistic IMU + lidar noise | mean deviation 0.10 m, max 0.35 m |
| Route, 3x IMU noise + 3x lidar noise | mean 0.21 m, max 0.76 m, min clearance 2.40 m, landed 0.38 m from goal |
| Hover, 3 m/s wind + gusts to 10 m/s | 8.4 deg tilt, SLAM error max 0.19 m, drift max 0.65 m while holding height |
| Route, same wind | mean 0.14 m, max 0.53 m, min clearance 2.20 m, landed 0.69 m from goal |
| Hover 2 min at goal behind 2 m wall (`v1b`) | SLAM error 0.49 m, drifted 0.47 m north |
| Same, 4 m wall added north of goal (`v1c`) | SLAM error 0.09 m, drift 0.08 m; route mean 0.07 m |
| Square route in a 36-tree forest, no walls (`forest_v1`) | SLAM error mean 0.05 m, max 0.20 m; route mean 0.05 m |
| Hover in a 6 m wide corridor (`corridor_v1`) | SLAM blind along the corridor: error up to 7.4 m east, 0.02 m north; landed 9.1 m from takeoff |

Details: [Day 23](results/day23_walls_test.md), [Day 24](results/day24_repeats.md),
[Day 25](results/day25_noise.md), [Day 26](results/day26_wind.md), [Phase C walls](results/phaseC_walls.md), [Phase C forest](results/phaseC_forest.md).

## Key findings

1. **Per-point lidar timing matters.** Gazebo's lidar gives no per-point timestamps. Deriving
   each point's time from its azimuth in the sweep cut FAST-LIO2's error from 0.349 m to
   0.124 m in bag replay (ground time included).
2. **Visualisation can break real-time SLAM.** RViz used about 119% CPU during live runs.
   Turning it off brought live error from 0.18-0.19 m back to 0.12 m (ground time included).
3. **Speed matters once SLAM is in the control loop.** At PX4's default speed, SLAM-only error
   doubled (0.646 m) and the drone strayed to within 0.15 m of where a wall had been planned.
   Limiting speed to 2 m/s gave 0.320 m with no drift growth over time.
4. **The lidar sees the drone's own rotors.** Returns just beyond FAST-LIO2's 0.3 m cutoff
   created a false obstacle over the whole flight area. A 1 m self-filter in the mapper fixed it.
5. **East-west hover drift comes from missing geometry (degeneracy).** In the original world,
   where only a north wall and two thin trees constrain east-west motion, three SLAM-only hovers
   drifted east by 0.24-3.92 m while the estimate stayed near zero. With two east/west-facing
   walls added, two hovers of 6-7 minutes stayed within 0.17 m,
   and the drone's deviation from a planned route fell by about 60%. Small samples
   (3 vs 2 hovers, 4 vs 2 flights); see [Day 23](results/day23_walls_test.md) and
   [Day 24](results/day24_repeats.md).
6. **Evaluation pitfalls, caught and corrected:** time spent on the ground inflated accuracy
   (all headline figures are now airborne-only); FAST-LIO2 (x forward, y left, z up) and PX4
   (x forward, y right, z down) frames differ, with a 90-degree heading offset to north; and a
   launch file edited in `src/` but not rebuilt meant a modified world was never loaded. The
   correction is recorded in the results files.

7. **Robust to sensor noise.** The simulated IMU feeding FAST-LIO2 was originally noise-free.
   With realistic MEMS IMU noise and bias, hover and route-following accuracy were unchanged;
   with 3x that noise plus 3x lidar noise, the worst route deviation rose only from ~0.6 m to
   0.76 m. Scene geometry matters far more than sensor noise here (single run per level); see
   [Day 25](results/day25_noise.md).

8. **SLAM holds up in wind; descent is the weak point.** With 3 m/s wind plus gusts up to
   10 m/s, the drone leaned about 8 deg yet FAST-LIO2 error stayed under 0.19 m, and the
   behind-wall route was followed as well as in calm air (mean 0.14 m, max 0.53 m). Landing
   drifted downwind (0.69 m vs 0.37 m calm). The preflight check also caught one SLAM startup
   failure before takeoff (single run); see [Day 26](results/day26_wind.md).

9. **Obstacles below flight height don't anchor SLAM.** Hovering behind a 2 m wall at 3 m
   height, SLAM slid 0.5 m north-south (drift = SLAM error, so control was fine). Adding one
   4 m wall north of the goal cut SLAM error from 0.49 m to 0.09 m and route deviation to
   0.07 m mean. The same degeneracy as finding 5, now in the other axis (single run per world);
   see [Phase C](results/phaseC_walls.md).

10. **A forest of thin trunks is easy for lidar SLAM.** Flying an 8 m square among 36 tree
    trunks with no walls, FAST-LIO2 error averaged 0.05 m (max 0.20 m), as good as the walled
    world. The trunks give structure in every direction, consistent with finding 9
    (single run, route in clear lanes); see [Phase C](results/phaseC_forest.md).
11. **A featureless corridor defeats lidar SLAM along its axis, and the fence cannot contain the drift.**
    In a 6 m wide corridor between two long walls (`corridor_v1`), a hover drifted 9.1 m along the
    corridor in 8 s while SLAM stayed within 0.6 m of the origin (SLAM error up to 7.4 m east,
    0.02 m north, 0.03 m vertical). The failure is silent. A ground-truth geofence tripped at the
    3 m limit, but PX4 lands on the same estimate and the drone came down about 6 m past the limit,
    so fence margins must include drift during landing. The cause of the initial push is not
    diagnosed. Details: `results/phaseC_corridor.md`.

## Limitations

- Simulation only, in a small world with six objects.
- Most results come from 1-4 runs, so they are indicative rather than averages.
- Wind acts on the rotors only (motor-model drag), and the drone drifts downwind while landing.
- The map treats unseen space as free, and it is built from a prior survey flight.
- The drone deviates up to about 1 m from its planned route, so planning relies on a 2 m margin.
- Planning is 2D, at a fixed flight height.
- The map frame assumes takeoff from the same spawn pose as the survey (about 0.2 m agreement).

## Future work

Done in v1.1: walls test, repeat runs, sensor noise and wind (see Robustness tests).
Planned next: voice control, harder worlds and moving obstacles: [docs/ROADMAP.md](docs/ROADMAP.md).

## Repository layout

| Path | Contents |
|------|----------|
| `src/drone_control/` | ROS 2 package: drone model (3D lidar, IMU, ground truth), worlds, launch file, square and hover flight nodes, FAST-LIO2 config (`config/gps_denied_3d.yaml`) |
| `tools/` | relay, PX4 bridge, mapper, A* planner, path follower, flight scripts, geofence, evaluation and plotting scripts, `stop_all.sh` |
| `results/` | per-day result notes, summary tables and plots |
| `maps/` | saved obstacle map and planned routes |
| `docs/` | RViz layout for replaying flights (`demo.rviz`) |

## Setup

Tested on Ubuntu 22.04 (WSL2) with ROS 2 Humble, PX4-Autopilot v1.14.3 (Gazebo Classic SITL)
and the Micro XRCE-DDS Agent. `px4_msgs` matching PX4 v1.14 must be built in the workspace.

```bash
# workspace
git clone git@github.com:worshub05/gps-denied-drone-slam.git ~/gpsdenied_ws
cd ~/gpsdenied_ws/src

# FAST-LIO2 (ROS 2 port) and its Livox dependency
sudo apt install -y ros-humble-pcl-ros libpcl-dev libeigen3-dev
git clone https://github.com/Livox-SDK/Livox-SDK2.git
(cd Livox-SDK2 && mkdir -p build && cd build && cmake .. && make -j4 && sudo make install)
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
(cd livox_ros_driver2 && ./build.sh humble)
git clone -b ros2 --recursive https://github.com/Ericsii/FAST_LIO.git
cp drone_control/config/gps_denied_3d.yaml FAST_LIO/config/

# build
cd ~/gpsdenied_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash

# custom drone model takes priority over PX4's stock model
echo 'export GAZEBO_MODEL_PATH=$HOME/gpsdenied_ws/src/drone_control/models:$GAZEBO_MODEL_PATH' >> ~/.bashrc

# evaluation
python3 -m pip install --user evo
```

### PX4 settings for GPS-denied flight

With the simulator running:

```bash
cd ~/PX4-Autopilot/build/px4_sitl_default/bin
./px4-param set EKF2_EV_CTRL 11      # vision: horizontal + vertical position + heading
./px4-param set EKF2_GPS_CTRL 0      # GPS off
./px4-param set EKF2_HGT_REF 3       # height from vision
./px4-param set EKF2_EV_DELAY 50     # FAST-LIO2 latency (ms)
./px4-param set EKF2_MAG_TYPE 5      # magnetometer off (vision provides heading)
./px4-param set MPC_XY_VEL_MAX 2.0   # 2 m/s horizontal speed limit
./px4-param save
```

To fly with GPS again: `EKF2_EV_CTRL 0`, `EKF2_GPS_CTRL 7`, `EKF2_HGT_REF 1`, `EKF2_MAG_TYPE 0`.

Or use the helper: `tools/px4_params.sh slam` / `tools/px4_params.sh gps`.

## Running a GPS-denied flight

Start each in its own terminal (after `source ~/gpsdenied_ws/install/setup.bash`):

```bash
HEADLESS=1 ros2 launch drone_control outdoor_sim.launch.py            # simulator
python3 ~/gpsdenied_ws/tools/lidar_ring_time_relay.py                 # lidar timing relay
ros2 launch fast_lio mapping.launch.py config_file:=gps_denied_3d.yaml rviz:=false
python3 ~/gpsdenied_ws/tools/fastlio_to_px4.py                        # FAST-LIO2 -> PX4
python3 ~/gpsdenied_ws/tools/gt_geofence.py                           # sim-only safety net
python3 ~/gpsdenied_ws/tools/follow_path.py ~/gpsdenied_ws/maps/path_behind_wall.json
```

Plan a new route on the saved map, then evaluate a recorded flight:

```bash
python3 tools/astar_planner.py --goal 0 11 --name behind_wall
python3 tools/eval_path_follow.py <bag> maps/path_behind_wall.json
```

Stop everything with `tools/stop_all.sh`.

## Author

**Shubham Worlikar**: [LinkedIn](https://www.linkedin.com/in/shubham-worlikar-7a5b33279), [GitHub](https://github.com/worshub05)
