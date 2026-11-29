#!/usr/bin/env python3
"""Phase C: how well does the drone hold position while hovering at a point (default: the
behind_wall goal, map (0, 11))? Uses ground truth (true position) and FAST-LIO2 (/Odometry).
Map frame = takeoff point (first ground-truth sample, drone on the ground), x east, y north.
Hover window = from the dispatcher's '"go behind the wall" done' to its next command
(/voice/status); if that is missing, the longest stretch within `radius` of the goal.

Usage: eval_goal_hover.py <bag> [goal_x goal_y] [radius]"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import String

bag = sys.argv[1]
goal = np.array([float(sys.argv[2]), float(sys.argv[3])]) if len(sys.argv) > 3 else np.array([0.0, 11.0])
radius = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
gt, est, status = [], [], []
while r.has_next():
    topic, data, t = r.read_next()
    if topic == '/iris/ground_truth/odom':
        p = deserialize_message(data, Odometry).pose.pose.position
        gt.append((t / 1e9, p.x, p.y, p.z))
    elif topic == '/Odometry':
        p = deserialize_message(data, Odometry).pose.pose.position
        est.append((t / 1e9, p.x, p.y, p.z))
    elif topic == '/voice/status':
        status.append((t / 1e9, deserialize_message(data, String).data))
gt, est = np.array(gt), np.array(est)
origin = gt[0, 1:4]
if origin[2] > 1.0:
    print('WARNING: bag starts in the air, map origin is not the takeoff point')
g_xy = gt[:, 1:3] - origin[:2]
air = gt[:, 3] > origin[2] + 1.5
near = air & (np.linalg.norm(g_xy - goal, axis=1) < radius)
if not near.any() and not status:
    sys.exit(f'no airborne samples within {radius} m of goal {goal.tolist()}')

t0 = next((t for t, m in status if '"go behind the wall" done' in m), None)
t1 = next((t for t, m in status if t0 is not None and t > t0 and
           ('starting' in m or 'landing now' in m or 'holding position' in m)), None)
if t0 is not None and t1 is not None:
    run = np.where(air & (gt[:, 0] >= t0) & (gt[:, 0] <= t1))[0]
    print('hover window taken from /voice/status')
else:
    idx = np.where(near)[0]
    splits = np.where(np.diff(idx) > 5)[0]
    runs = np.split(idx, splits + 1)
    run = max(runs, key=lambda a: gt[a[-1], 0] - gt[a[0], 0])
    t0, t1 = gt[run[0], 0], gt[run[-1], 0]
    print(f'hover window: longest stretch within {radius} m of the goal')
H = g_xy[run]
d_goal = np.linalg.norm(H - goal, axis=1)
mean_off = (H - goal).mean(axis=0)

sel = (est[:, 0] >= t0) & (est[:, 0] <= t1)
E = est[sel]
j = np.clip(np.searchsorted(gt[:, 0], E[:, 0]), 0, len(gt) - 1)
err = np.linalg.norm(E[:, 1:3] - g_xy[j], axis=1)

print(f'hover near goal {goal.tolist()}: {t1 - t0:.0f} s')
print(f'true distance from goal: mean {d_goal.mean():.2f} m, max {d_goal.max():.2f} m')
print(f'average offset: east {mean_off[0]:+.2f} m, north {mean_off[1]:+.2f} m')
print(f'SLAM error during hover: mean {err.mean():.2f} m, max {err.max():.2f} m')
