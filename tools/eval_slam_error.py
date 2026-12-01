#!/usr/bin/env python3
"""Phase C: FAST-LIO2 accuracy over a whole flight, from a bag recorded before takeoff.
Map frame = takeoff point (first ground-truth sample), x east, y north (same as /Odometry).
Airborne = ground truth more than 1.5 m above the takeoff height.

Usage: eval_slam_error.py <bag>
Prints airborne time, distance flown, SLAM position error (mean / RMSE / max, horizontal and
vertical), and where the drone really landed relative to takeoff."""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
gt, est = [], []
while r.has_next():
    topic, data, t = r.read_next()
    if topic in ('/iris/ground_truth/odom', '/Odometry'):
        p = deserialize_message(data, Odometry).pose.pose.position
        (gt if topic == '/iris/ground_truth/odom' else est).append((t / 1e9, p.x, p.y, p.z))
gt, est = np.array(gt), np.array(est)
origin = gt[0, 1:4]
if origin[2] > 1.0:
    print('WARNING: bag starts in the air, results are not meaningful')
G = gt[:, 1:4] - origin                      # truth in map frame
air_t = gt[G[:, 2] > 1.5, 0]
if len(air_t) == 0:
    sys.exit('no airborne samples')
t0, t1 = air_t[0], air_t[-1]
E = est[(est[:, 0] >= t0) & (est[:, 0] <= t1)]
j = np.clip(np.searchsorted(gt[:, 0], E[:, 0]), 0, len(gt) - 1)
d = E[:, 1:4] - G[j]
h = np.linalg.norm(d[:, :2], axis=1)
v = np.abs(d[:, 2])
A = G[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
dist = np.sum(np.linalg.norm(np.diff(A[:, :2], axis=0), axis=1))

print(f'airborne: {t1 - t0:.0f} s, {dist:.1f} m flown')
print(f'SLAM horizontal error: mean {h.mean():.2f} m, RMSE {np.sqrt((h**2).mean()):.2f} m, max {h.max():.2f} m')
print(f'SLAM vertical error:   mean {v.mean():.2f} m, max {v.max():.2f} m')
print(f'final SLAM error: {h[-1]:.2f} m')
far = int(np.argmax(np.linalg.norm(G[j][:, :2], axis=1)))
print(f'SLAM error along east / north (mean abs): {np.abs(d[:, 0]).mean():.2f} / {np.abs(d[:, 1]).mean():.2f} m'
      f' (max {np.abs(d[:, 0]).max():.2f} / {np.abs(d[:, 1]).max():.2f} m)')
print(f'at the farthest point ({np.linalg.norm(G[j][far, :2]):.1f} m from takeoff): '
      f'SLAM error east {d[far, 0]:+.2f}, north {d[far, 1]:+.2f} m')
print(f'landed {np.linalg.norm(G[-1, :2]):.2f} m from takeoff (east {G[-1,0]:+.2f}, north {G[-1,1]:+.2f})')
