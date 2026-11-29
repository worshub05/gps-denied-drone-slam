#!/usr/bin/env python3
"""Phase C Day 34: write worlds/forest_v1.world (36 tree trunks, no walls).
Layout comes from tools/forest_layout.py so the geofence uses the same trees."""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from forest_layout import TREES

OUT = os.path.expanduser('~/gpsdenied_ws/src/drone_control/worlds/forest_v1.world')
head = """<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://asphalt_plane</uri></include>
"""
tree = """    <model name="tree_{i}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></visual>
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
body = ''.join(tree.format(i=i, x=x, y=y, z=h / 2, r=r, h=h) for i, (x, y, r, h) in enumerate(TREES))
os.makedirs(os.path.dirname(OUT), exist_ok=True)
open(OUT, 'w').write(head + body + tail)
print(f'wrote {OUT} with {len(TREES)} trees')
