#!/usr/bin/env python3
"""Drive the walker box back and forth along world y (Phase D).
Turns around using its ground-truth world position, so the plugin's odometry is not needed."""
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

SPEED = float(os.environ.get('WALKER_SPEED', '0.8'))   # m/s
Y_MIN = float(os.environ.get('WALKER_Y_MIN', '-4.0'))  # world frame, m
Y_MAX = float(os.environ.get('WALKER_Y_MAX', '4.0'))


class Walker(Node):
    def __init__(self):
        super().__init__('walker')
        self.dir = 1.0          # +1 = towards +y (the box faces +y)
        self.have_pos = False
        self.pub = self.create_publisher(Twist, '/walker/cmd_vel', 10)
        self.create_subscription(Odometry, '/walker/ground_truth', self.on_gt, 10)
        self.create_timer(0.05, self.tick)

    def on_gt(self, msg):
        y = msg.pose.pose.position.y
        self.have_pos = True
        if self.dir > 0 and y >= Y_MAX:
            self.dir = -1.0
        elif self.dir < 0 and y <= Y_MIN:
            self.dir = 1.0

    def tick(self):
        t = Twist()
        if self.have_pos:        # stand still until the first position arrives
            t.linear.x = self.dir * SPEED
        self.pub.publish(t)


def main():
    rclpy.init()
    rclpy.spin(Walker())


if __name__ == '__main__':
    main()
