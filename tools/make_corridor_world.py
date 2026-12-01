#!/usr/bin/env python3
"""Phase C Day 35: write worlds/corridor_v1.world.
Two long parallel walls (50 m x 0.3 m x 4 m) 6 m apart, centred on the spawn (world 1, 1),
open at both ends. Along the corridor every lidar scan looks the same: a classic
degenerate case for lidar SLAM. Across it, the walls fix the position."""
import os

OUT = os.path.expanduser('~/gpsdenied_ws/src/drone_control/worlds/corridor_v1.world')
WALLS = [('wall_south', 19.0, -2.0), ('wall_north', 19.0, 4.0)]   # (name, world x, world y)
head = """<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://asphalt_plane</uri></include>
"""
wall = """    <model name="{n}">
      <static>true</static>
      <pose>{x} {y} 2 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>50 0.3 4</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>50 0.3 4</size></box></geometry>
          <material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/Grey</name></script></material>
        </visual>
      </link>
    </model>
"""
tail = """    <physics name='default_physics' default='0' type='ode'>
      <gravity>0 0 -9.8066</gravity>
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
  </world>
</sdf>
"""
os.makedirs(os.path.dirname(OUT), exist_ok=True)
open(OUT, 'w').write(head + ''.join(wall.format(n=n, x=x, y=y) for n, x, y in WALLS) + tail)
print(f'wrote {OUT}')
