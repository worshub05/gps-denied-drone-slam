#!/usr/bin/env python3
"""Day 30: voice command dispatcher. Turns /voice/command into PX4 offboard actions.

Commands (std_msgs/String on /voice/command):
  take off            arm and climb to 3 m above the takeoff point, then hover
  hover / stop        hold the current position (stop also cancels a route)
  go behind the wall  fly maps/path_behind_wall.json, then hover at the end
  go past the rock    fly maps/path_past_rock.json, then hover at the end
  fly the square      fly maps/path_forest_square.json (forest world), then hover
  run the corridor    fly 30 m along the corridor and back (corridor world), then hover
  go home             retrace the last route back to the takeoff point, then hover
  land                land where it is (PX4 auto-land), always accepted when airborne

Safety rules:
  - stop / hover / land / go home are accepted at any time while airborne
  - a route starts only while hovering within HOME_RADIUS of its own first waypoint, so the
    drone never flies straight across the map between routes
  - a new route is refused while another route is running (say "stop" first)
  - anything else, or a command that does not fit the current state, is ignored
Status messages are published on /voice/status.
"""
import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          TimesyncStatus, VehicleLocalPosition, VehicleStatus)

CMD_DO_SET_MODE = 176
CMD_ARM_DISARM = 400
CMD_NAV_LAND = 21

ALT = 3.0               # m, flight height
ARRIVE_DISTANCE = 0.5   # m, same corner-hold rule as follow_path.py
ARRIVE_SPEED = 0.3      # m/s
HOLD_TIME = 1.5         # s
HOME_RADIUS = 1.0       # m, a route may only start this close to its own first waypoint

MAPS = os.path.expanduser('~/gpsdenied_ws/maps')
ROUTES = {
    'go behind the wall': os.path.join(MAPS, 'path_behind_wall.json'),
    'go past the rock': os.path.join(MAPS, 'path_past_rock.json'),
    'fly the square': os.path.join(MAPS, 'path_forest_square.json'),
    'run the corridor': os.path.join(MAPS, 'path_corridor_run.json'),
}

IDLE, ARMING, HOLD, ROUTE, LANDING = 'IDLE', 'ARMING', 'HOLD', 'ROUTE', 'LANDING'


class VoiceDispatcher(Node):
    def __init__(self):
        super().__init__('voice_dispatcher')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.routes = {k: [tuple(w) for w in json.load(open(p))['waypoints_px4']]
                       for k, p in ROUTES.items() if os.path.exists(p)}
        self.offset_us = None
        self.pos = None
        self.vel = (0.0, 0.0, 0.0)
        self.armed = False
        self.state = IDLE
        self.target = None          # current position setpoint (NED)
        self.home = (0.0, 0.0)
        self.route = []             # waypoints being flown now
        self.route_name = ''
        self.wp = 0
        self.hold_start = None
        self.arm_ticks = 0
        self.last_route = []        # route flown out from home, for "go home"
        self.reached = -1           # last waypoint of last_route reached

        self.create_subscription(TimesyncStatus, '/fmu/out/timesync_status', self.on_timesync, qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.on_pos, qos)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.on_status, qos)
        self.create_subscription(String, '/voice/command', self.on_command, 10)
        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)
        self.status_pub = self.create_publisher(String, '/voice/status', 10)
        self.create_timer(0.1, self.tick)
        self.say(f'voice dispatcher ready, routes: {list(self.routes)}')

    # ---------- helpers ----------
    def say(self, text):
        self.get_logger().info(f'[{self.state}] {text}')
        self.status_pub.publish(String(data=f'[{self.state}] {text}'))

    def on_timesync(self, msg):
        self.offset_us = msg.estimated_offset

    def on_pos(self, msg):
        self.pos = (msg.x, msg.y, msg.z)
        self.vel = (msg.vx, msg.vy, msg.vz)

    def on_status(self, msg):
        was_armed = self.armed
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if was_armed and not self.armed and self.state in (LANDING, HOLD, ROUTE):
            self.state = IDLE
            self.say('landed and disarmed')

    def now_us(self):
        return self.get_clock().now().nanoseconds // 1000 - self.offset_us

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = command
        msg.param1 = p1
        msg.param2 = p2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def hold_here(self):
        self.target = (self.pos[0], self.pos[1], -ALT)
        self.state = HOLD
        self.route = []

    def dist_home(self):
        return math.dist(self.pos[:2], self.home)

    def start_route(self, name, waypoints):
        self.route, self.route_name, self.wp, self.hold_start = list(waypoints), name, 0, None
        self.state = ROUTE
        self.say(f'starting "{name}" ({len(self.route)} waypoints)')

    # ---------- voice commands ----------
    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if self.offset_us is None or self.pos is None:
            self.say(f'"{cmd}" ignored: no PX4 data yet')
            return
        airborne = self.state in (HOLD, ROUTE)

        if cmd == 'land':
            if airborne or self.state == ARMING:
                self.send_command(CMD_NAV_LAND)
                self.state = LANDING
                self.route = []
                self.say('landing now')
            else:
                self.say('"land" ignored: not flying')

        elif cmd in ('stop', 'hover'):
            if airborne:
                was = f' (cancelled "{self.route_name}")' if self.state == ROUTE else ''
                self.hold_here()
                self.say(f'holding position{was}')
            else:
                self.say(f'"{cmd}" ignored: not flying')

        elif cmd == 'take off':
            if self.state == IDLE and not self.armed:
                self.home = (self.pos[0], self.pos[1])
                self.target = (self.pos[0], self.pos[1], -ALT)
                self.last_route, self.reached = [], -1
                self.arm_ticks = 0
                self.state = ARMING
                self.say(f'taking off to {ALT:.0f} m')
            else:
                self.say('"take off" ignored: already flying')

        elif cmd in self.routes:
            if self.state == ROUTE:
                self.say(f'"{cmd}" refused: busy with "{self.route_name}", say stop first')
            elif self.state != HOLD:
                self.say(f'"{cmd}" refused: say take off first')
            elif math.dist(self.pos[:2], self.routes[cmd][0][:2]) > HOME_RADIUS:
                d = math.dist(self.pos[:2], self.routes[cmd][0][:2])
                self.say(f'"{cmd}" refused: {d:.1f} m from the route start, say go home first')
            elif self.pos[2] > -(ALT - 0.5):
                self.say(f'"{cmd}" refused: still climbing')
            else:
                self.last_route, self.reached = self.routes[cmd], -1
                self.start_route(cmd, self.routes[cmd])

        elif cmd == 'go home':
            if not airborne:
                self.say('"go home" ignored: not flying')
            elif self.dist_home() < ARRIVE_DISTANCE:
                self.hold_here()
                self.say('already home, holding')
            else:
                if self.last_route and self.reached >= 0:
                    back = list(reversed(self.last_route[:self.reached + 1]))
                else:
                    back = [(self.home[0], self.home[1], -ALT)]
                self.last_route, self.reached = [], -1
                self.start_route('go home', back)

        else:
            self.say(f'"{cmd}" ignored: unknown command')

    # ---------- 10 Hz control loop ----------
    def tick(self):
        if self.offset_us is None or self.state in (IDLE, LANDING):
            return
        mode = OffboardControlMode()
        mode.timestamp = self.now_us()
        mode.position = True
        self.offboard_pub.publish(mode)

        if self.state == ARMING:
            self.arm_ticks += 1
            if self.arm_ticks == 20:        # stream setpoints 2 s before switching
                self.send_command(CMD_DO_SET_MODE, 1.0, 6.0)
                self.send_command(CMD_ARM_DISARM, 1.0)
            if self.arm_ticks > 20 and self.armed:
                self.state = HOLD
                self.say('armed, climbing and holding over home')
            elif self.arm_ticks > 100:      # 10 s without arming: give up
                self.state = IDLE
                self.say('arming failed (check preflight), back to idle')
                return

        if self.state == ROUTE and self.pos is not None:
            self.target = self.route[self.wp]
            now = self.get_clock().now().nanoseconds / 1e9
            speed = math.dist(self.vel, (0.0, 0.0, 0.0))
            if math.dist(self.pos, self.target) < ARRIVE_DISTANCE and speed < ARRIVE_SPEED:
                if self.hold_start is None:
                    self.hold_start = now
                elif now - self.hold_start >= HOLD_TIME:
                    if self.route_name != 'go home':
                        self.reached = self.wp
                    self.say(f'reached waypoint {self.wp}')
                    self.wp += 1
                    self.hold_start = None
                    if self.wp == len(self.route):
                        done = self.route_name
                        self.target = self.route[-1]
                        self.state = HOLD
                        self.route = []
                        self.say(f'"{done}" done, holding. Say land, go home or another command')
            else:
                self.hold_start = None

        sp = TrajectorySetpoint()
        sp.timestamp = self.now_us()
        sp.position = [float(v) for v in self.target]
        sp.yaw = 0.0
        self.setpoint_pub.publish(sp)


def main():
    rclpy.init()
    node = VoiceDispatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
