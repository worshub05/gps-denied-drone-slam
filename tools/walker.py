#!/usr/bin/env python3
"""Drive the walker box back and forth along its heading (Phase D).
Uses the walker's own odometry, so speed in a slow simulation does not change the distance."""
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

SPEED = float(os.environ.get('WALKER_SPEED', '0.8'))    # m/s
LENGTH = float(os.environ.get('WALKER_LENGTH', '8.0'))  # m


class Walker(Node):
    def __init__(self):
        super().__init__('walker')
        self.dir = 1.0
        self.x = 0.0
        self.pub = self.create_publisher(Twist, '/walker/cmd_vel', 10)
        self.create_subscription(Odometry, '/walker/odom', self.on_odom, 10)
        self.create_timer(0.05, self.tick)

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        if self.dir > 0 and self.x >= LENGTH:
            self.dir = -1.0
        elif self.dir < 0 and self.x <= 0.0:
            self.dir = 1.0

    def tick(self):
        t = Twist()
        t.linear.x = self.dir * SPEED
        self.pub.publish(t)


def main():
    rclpy.init()
    rclpy.spin(Walker())


if __name__ == '__main__':
    main()
