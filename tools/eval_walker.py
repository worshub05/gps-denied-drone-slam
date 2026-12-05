#!/usr/bin/env python3
"""Phase D: closest approach to the walker and whether the lidar cloud shows it.
usage: eval_walker.py <bag name>   (run from ~/gpsdenied_ws/bags)"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
gt, wk, clouds = [], [], []
while r.has_next():
    t, d, ts = r.read_next()
    if t in ('/iris/ground_truth/odom', '/walker/ground_truth'):
        p = deserialize_message(d, Odometry).pose.pose.position
        (gt if t == '/iris/ground_truth/odom' else wk).append((ts / 1e9, p.x, p.y, p.z))
    elif t == '/cloud_registered':
        clouds.append((ts / 1e9, d))
gt, wk = np.array(gt), np.array(wk)
if len(wk) == 0 or len(gt) == 0:
    sys.exit('missing /iris/ground_truth/odom or /walker/ground_truth in the bag')
o = gt[0, 1:3]                                 # world position of takeoff = map origin
air = np.where(gt[:, 3] - gt[0, 3] > 1.5)[0]
if len(air) == 0:
    sys.exit('drone never rose above 1.5 m')
t0, t1 = gt[air[0], 0], gt[air[-1], 0]

def walker_at(t):
    return wk[min(np.searchsorted(wk[:, 0], t), len(wk) - 1), 1:3]

dist = np.array([np.hypot(*(gt[i, 1:3] - walker_at(gt[i, 0]))) for i in air])
print(f'airborne {t1 - t0:.0f} s; drone to walker horizontal distance: min {dist.min():.2f} m, mean {dist.mean():.2f} m')

rows = []
for k, (ts, raw) in enumerate(clouds):
    if k % 3 or not (t0 + 5 < ts < t1 - 5):
        continue
    msg = deserialize_message(raw, PointCloud2)
    arr = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    try:
        pts = np.stack([np.asarray(arr['x']), np.asarray(arr['y']), np.asarray(arr['z'])], axis=1)
    except Exception:
        pts = np.array([tuple(p) for p in arr], dtype=np.float64).reshape(-1, 3)
    w = walker_at(ts) - o                      # walker in the map frame
    near = (np.hypot(pts[:, 0] - w[0], pts[:, 1] - w[1]) < 0.6) & (pts[:, 2] > 0.5) & (pts[:, 2] < 4.0)
    j = min(np.searchsorted(gt[:, 0], ts), len(gt) - 1)
    rows.append((np.hypot(*(gt[j, 1:3] - walker_at(ts))), near.sum()))
rows = np.array(rows)
print(f'{len(rows)} scans checked (cloud points within 0.6 m of the walker, height 0.5-4 m, map frame)')
for lo, hi in ((0, 2.5), (2.5, 4.0), (4.0, 99)):
    s = (rows[:, 0] >= lo) & (rows[:, 0] < hi)
    if s.sum():
        print(f'  walker {lo:.1f}-{min(hi, 9.9):.1f} m away: {s.sum():3d} scans, mean {rows[s, 1].mean():5.1f} points, {100 * (rows[s, 1] >= 5).mean():3.0f}% of scans with >= 5')
