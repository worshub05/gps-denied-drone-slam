# Simulator-only safety net: stops the flight script if ground truth leaves a safe box,
# so PX4's failsafe lands the drone. Uses ground truth because PX4's own geofence relies
# on the same SLAM estimate that may be wrong.
import os
import subprocess
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

LIMITS = {'x_min': -5.5, 'x_max': 12.0, 'y_min': -4.5, 'y_max': 14.0, 'z_max': 5.0}
# keep-out boxes around obstacles (world frame: obstacle extent + 1 m)
EXCLUDE = {'north_wall': (-6.6, 6.2, 6.4, 9.2), 'rock_1': (4.0, 8.0, 0.0, 4.0)}
if os.environ.get('GPSD_WORLD', 'outdoor_v1').startswith(('outdoor_v1b', 'outdoor_v1c')):
    EXCLUDE.update({'east_wall': (10.85, 13.2, -5.0, 7.0), 'west_wall': (-8.2, -5.8, -5.0, 7.0)})


if os.environ.get('GPSD_WORLD', '').startswith('forest'):
    # forest_v1: box around the 8 m square route, keep-out 1 m around every trunk
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from forest_layout import TREES
    LIMITS = {'x_min': -2.0, 'x_max': 12.0, 'y_min': -2.0, 'y_max': 12.0, 'z_max': 5.0}
    EXCLUDE = {f'tree_{i}': (x - r - 1, x + r + 1, y - r - 1, y + r + 1)
               for i, (x, y, r, h) in enumerate(TREES)}


if os.environ.get('GPSD_WORLD', '').startswith('corridor'):
    # corridor_v1: walls at world y = -2 and 4 (centre line y = 1), flight along x from 1 to 31
    LIMITS = {'x_min': -3.0, 'x_max': 38.0, 'y_min': -0.5, 'y_max': 2.5, 'z_max': 5.0}
    EXCLUDE = {}


class Geofence(Node):
    def __init__(self):
        super().__init__('gt_geofence')
        self.tripped = False
        self.create_subscription(Odometry, '/iris/ground_truth/odom', self.on_gt, 10)
        self.get_logger().info(f'geofence active: {LIMITS}, keep-out: {list(EXCLUDE)}')

    def on_gt(self, msg):
        p = msg.pose.pose.position
        if self.tripped and p.z < 0.4:
            self.tripped = False        # landed: re-arm for the next flight
            self.get_logger().info('landed, geofence re-armed')
        if self.tripped or p.z < 1.0:
            return
        inside = (LIMITS['x_min'] < p.x < LIMITS['x_max'] and
                  LIMITS['y_min'] < p.y < LIMITS['y_max'] and p.z < LIMITS['z_max'])
        hit = [n for n, (x0, x1, y0, y1) in EXCLUDE.items() if x0 < p.x < x1 and y0 < p.y < y1]
        if not inside or hit:
            self.tripped = True
            self.get_logger().error(
                f'GEOFENCE BREACH at x={p.x:.2f} y={p.y:.2f} {hit}, stopping flight script')
            subprocess.run(['pkill', '-9', '-f', 'square_flight|lawnmower_flight|takeoff_hover|follow_path|voice_dispatcher'])


def main():
    rclpy.init()
    rclpy.spin(Geofence())


if __name__ == '__main__':
    main()
