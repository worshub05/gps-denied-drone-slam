#!/usr/bin/env python3
"""forest_v1.world + a tall box that walks back and forth (Phase D)."""
import os, sys

WS = os.path.expanduser('~/gpsdenied_ws')
WORLDS = os.path.join(WS, 'src/drone_control/worlds')
X, Y0, YAW = 3.0, -4.0, 1.5708        # start (world frame), heading +y
SX, SY, SZ = 0.5, 0.5, 4.5            # box size (m); tall so the 3 m lidar sees it

MODEL = f"""
    <model name='walker'>
      <pose>{X} {Y0} {SZ/2} 0 0 {YAW}</pose>
      <link name='walker_link'>
        <gravity>false</gravity>
        <inertial>
          <mass>20</mass>
          <inertia><ixx>10</ixx><iyy>10</iyy><izz>10</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name='col'><geometry><box><size>{SX} {SY} {SZ}</size></box></geometry></collision>
        <visual name='vis'>
          <geometry><box><size>{SX} {SY} {SZ}</size></box></geometry>
          <material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material>
        </visual>
      </link>
      <plugin name='walker_drive' filename='libgazebo_ros_planar_move.so'>
        <ros><namespace>/walker</namespace></ros>
        <command_topic>cmd_vel</command_topic>
        <odometry_topic>odom</odometry_topic>
        <odometry_frame>odom</odometry_frame>
        <robot_base_frame>walker_link</robot_base_frame>
        <odometry_rate>20.0</odometry_rate>
        <publish_odom>true</publish_odom>
        <publish_odom_tf>false</publish_odom_tf>
      </plugin>
      <plugin name='walker_gt' filename='libgazebo_ros_p3d.so'>
        <ros><namespace>/walker</namespace><remapping>odom:=ground_truth</remapping></ros>
        <body_name>walker_link</body_name>
        <frame_name>world</frame_name>
        <update_rate>20.0</update_rate>
      </plugin>
    </model>
"""

src = open(os.path.join(WORLDS, 'forest_v1.world')).read()
i = src.rfind('</world>')
if i < 0:
    sys.exit('no </world> found in forest_v1.world')
out = os.path.join(WORLDS, 'forest_v1_walker.world')
open(out, 'w').write(src[:i] + MODEL + src[i:])
print('wrote', out)
