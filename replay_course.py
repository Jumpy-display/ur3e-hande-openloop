#!/usr/bin/env python3
"""Replay one precomputed pick on the ENME480 UR3e with the Robotiq Hand-E. Open loop: nothing reacts to the cube.

    python3 replay_course.py ur3e_trajectories.json --list
    python3 replay_course.py ur3e_trajectories.json --traj marked_spot_center --dry-run   (prints only, needs no ROS)
    python3 replay_course.py ur3e_trajectories.json --traj marked_spot_center --step      (Enter before every command)
    python3 replay_course.py ur3e_trajectories.json --traj marked_spot_center

Topics:  ur3e/command      (ur3e_mrc_msgs/CommandUR3e)   one joint target at a time; io_0 (vacuum) always False
         ur3e/position     (ur3e_mrc_msgs/PositionUR3e)  used to wait until each target is reached
         ur3/grip_command  (std_msgs/Bool)               True = OPEN, False = CLOSE, as in ur3e_mrc_robotiq.cpp
Angles are in the course convention (the course nodes add +pi/2 to joint 1 and -pi/2 to joint 4).
Ctrl-C stops further commands; a move already sent still finishes, so keep the e-stop in reach.
"""
import argparse
import json
import math
import sys
import time

TOL = 0.01              # rad, target counted as reached (same as the course node)
MOVE_TIME = 2.0         # s, the course node takes this long for every move, even a very short one
STILL = 0.3             # s without joint motion before a move counts as finished
SETTLE = 1.0            # s after that, robot time
SETTLE_WALL = 2.0       # s after that, wall time: the simulated course node ignores commands for 1 s after a move
GRIP_WAIT = 1.5         # s for the fingers to finish
START_TIMEOUT = 5.0     # s without any joint motion after a command
MAX_STEP = 0.5          # rad, largest joint change allowed between consecutive waypoints in the file


class Abort(Exception):
    pass


def biggest(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def load(path):
    trajs = json.load(open(path))['trajectories']
    for t in trajs:
        c = t['commands']
        q = [x['q'] for x in c if x['type'] == 'move']
        assert all(len(v) == 6 and all(math.isfinite(u) and abs(u) < 2 * math.pi for u in v) for v in q), t['name']
        assert all(biggest(u, v) <= MAX_STEP for u, v in zip(q, q[1:])), f"{t['name']}: waypoints too far apart"
        assert c[0] == {'step': 'open', 'type': 'gripper', 'state': 'open'} and c[1]['step'] == 'home', t['name']
        assert all(x['type'] == 'move' or x['state'] in ('open', 'closed') for x in c), t['name']
    return trajs


def describe(c):
    if c['type'] == 'gripper':
        return f"{c['step']:7s} gripper {c['state'].upper()}"
    return f"{c['step']:7s} joints (course, rad) {[round(v, 4) for v in c['q']]}"


class Robot:
    def __init__(self, sim_time):
        import rclpy
        from rclpy.parameter import Parameter
        from std_msgs.msg import Bool
        from ur3e_mrc_msgs.msg import CommandUR3e, PositionUR3e
        self.rclpy, self.Bool, self.CommandUR3e = rclpy, Bool, CommandUR3e
        rclpy.init()
        self.node = rclpy.create_node('ur3e_openloop_replay',
                                      parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.arm = self.node.create_publisher(CommandUR3e, 'ur3e/command', 10)
        self.hand = self.node.create_publisher(Bool, 'ur3/grip_command', 10)
        self.q, self.seen = None, 0.0
        self.node.create_subscription(PositionUR3e, 'ur3e/position', self.on_position, 10)

    def on_position(self, msg):
        self.q, self.seen = list(msg.position), time.monotonic()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.05)
        if self.q is not None and time.monotonic() - self.seen > 2.0:
            raise Abort('ur3e/position stopped')

    def ready(self):
        checks = {'ur3e/position has no data (course topics node not running?)': lambda: self.q is not None,
                  'nothing listens on ur3e/command (course control node not running?)':
                      lambda: self.arm.get_subscription_count() > 0,
                  'nothing listens on ur3/grip_command (Hand-E node not running?)':
                      lambda: self.hand.get_subscription_count() > 0,
                  'no /clock (remove --sim-time on the real robot)': lambda: self.now() > 0}
        end = time.monotonic() + 15
        while not all(ok() for ok in checks.values()):
            if time.monotonic() > end:
                raise Abort('; '.join(text for text, ok in checks.items() if not ok()))
            self.spin()
        self.pause(0.0, 1.0)                            # a message sent right after connecting can be lost

    def pause(self, robot_s, wall_s):
        r, w = self.now(), time.monotonic()
        while self.now() - r < robot_s or time.monotonic() - w < wall_s:
            self.spin()

    def gripper(self, state):
        for _ in range(3 if state == 'open' else 1):    # a lost 'open' would send closed fingers down onto the cube
            self.hand.publish(self.Bool(data=state == 'open'))
            self.pause(0.0, 0.2)
        self.pause(GRIP_WAIT, GRIP_WAIT)

    def move(self, q, timeout):
        start, need = self.q, biggest(self.q, q)
        msg = self.CommandUR3e()
        msg.destination, msg.v, msg.a, msg.io_0 = [float(v) for v in q], 1.0, 1.0, False
        self.arm.publish(msg)
        t0 = self.now()
        while biggest(self.q, q) >= TOL:
            self.spin()
            t = self.now() - t0
            if t > START_TIMEOUT and need > 0.02 and biggest(self.q, start) < 0.002:
                raise Abort('the arm did not start moving: command ignored, or the control node needs a restart')
            if t > timeout:
                raise Abort(f'target not reached in {timeout:.0f} s, worst joint is {biggest(self.q, q):.3f} rad off')
        took = self.now() - t0
        last, since = self.q, self.now()                # within TOL is not the end of the move: wait until it stops
        while self.now() - since < STILL or self.now() - t0 < MOVE_TIME:
            self.spin()
            if biggest(self.q, last) > 0.001:
                last, since = self.q, self.now()
            if self.now() - t0 > timeout:
                raise Abort(f'the arm did not come to rest in {timeout:.0f} s')
        self.pause(SETTLE, SETTLE_WALL)
        return took


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('file')
    p.add_argument('--traj', help='trajectory name, see --list')
    p.add_argument('--list', action='store_true')
    p.add_argument('--dry-run', action='store_true', help='print the commands and stop, no ROS')
    p.add_argument('--step', action='store_true', help='wait for Enter before every command')
    p.add_argument('--yes', action='store_true', help='skip the start question')
    p.add_argument('--sim-time', action='store_true', help='Gazebo only: time the pauses on /clock')
    p.add_argument('--max-home-change', type=float, default=0.8,
                   help='refuse to start if any joint is further than this from home (rad, default 0.8): '
                        'the course node covers any distance in 2 s')
    p.add_argument('--move-timeout', type=float, default=30.0, help='s per move; long enough for a 10%% speed slider')
    a = p.parse_args()
    trajs = load(a.file)
    if a.list:
        for t in trajs:
            print(f"{t['name']:20s} cube at x = {t['cube_xy_m'][0]:+.5f} m, y = {t['cube_xy_m'][1]:.3f} m")
        return
    traj = next((t for t in trajs if t['name'] == a.traj), None)
    if traj is None:
        sys.exit('choose --traj from: ' + ', '.join(t['name'] for t in trajs))
    cmds = traj['commands']
    print(f"{traj['name']}: 4 cm cube at x = {traj['cube_xy_m'][0]:+.5f} m, y = {traj['cube_xy_m'][1]:.3f} m, "
          'square to the table')
    for i, c in enumerate(cmds):
        print(f'  {i}  {describe(c)}')
    if a.dry_run:
        return
    robot, i = None, 0
    try:
        robot = Robot(a.sim_time)
        robot.ready()
        far = biggest(robot.q, cmds[1]['q'])
        print(f'connected; the furthest joint is {far:.2f} rad from home')
        if far > a.max_home_change:
            raise Abort(f'more than {a.max_home_change} rad from home: move the arm near home first')
        if not a.yes and input('Cube placed, area clear, e-stop in reach? Type "yes" to start: ').strip() != 'yes':
            raise Abort('not started')
        robot.seen = time.monotonic()                   # no messages are read while waiting for the answer
        for i, c in enumerate(cmds):
            if a.step:
                input(f'Enter to send {i}  {describe(c)}')
                robot.seen = time.monotonic()           # no messages are read while waiting for Enter
                robot.pause(0.0, 0.3)
            if c['type'] == 'gripper':
                robot.gripper(c['state'])
                print(f"[{i}] gripper {c['state']}", flush=True)
            else:
                print(f"[{i}] {c['step']} reached in {robot.move(c['q'], a.move_timeout):.1f} s", flush=True)
        print('done, the gripper is still closed. To release, support the cube and run:\n'
              '  ros2 topic pub --once /ur3/grip_command std_msgs/msg/Bool "{data: true}"')
    except Abort as e:
        sys.exit(f'STOPPED at command {i}: {e}. No further commands sent.')
    except (KeyboardInterrupt, EOFError):
        sys.exit(f'\nINTERRUPTED at command {i}. No further commands sent.')
    finally:
        if robot is not None:
            robot.node.destroy_node()
            robot.rclpy.try_shutdown()


if __name__ == '__main__':
    main()
