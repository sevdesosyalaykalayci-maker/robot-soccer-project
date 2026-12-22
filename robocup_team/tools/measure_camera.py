#!/usr/bin/env python3
"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Measures the camera localisation of the real robots, without ground truth.

Run it after sourcing ROS 2 (source /opt/ros/jazzy/setup.bash):

  The lab's motion capture (/mocap/rigid_bodies) is read by default; the
  robot is given by the name of its rigid body (e.g. robot5).

  1. Noise + update rate + gaps (robot standing still, NOT driven):
       python3 measure_camera.py still --robot robot5 --time 20

  2. Marker offset (robot turns on the spot; the script drives it):
       python3 measure_camera.py spin --robot robot5 --time 10

  3. Heading offset (robot drives straight forward ~0.5 m):
       python3 measure_camera.py straight --robot robot5

  4. Delay (robot stands still, then gets a drive command):
       python3 measure_camera.py delay --robot robot5

  5. Distance between two robots (put them so they touch; should be 0.33 m):
       python3 measure_camera.py pair --robot robot5 --other robot4 --time 10

  6. Position at a known point (put the robot on e.g. the centre spot):
       python3 measure_camera.py point --robot robot5 --x 0.0 --y 0.0 --time 10

Topic names and message types can be changed with --pose-type, --mocap-topic,
--pose-topic, --cmd-topic and --cmd-type (see --help). The wheel command
default is the simulation's /<robot>/wheel_velocity_controller/commands
(std_msgs/Float64MultiArray, rad/s): set --cmd-topic to the real robot's.
Every run also writes the recorded poses to <mode>_<robot>.csv.
"""
import argparse
import csv
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray

WHEEL_RADIUS = 0.036
WHEEL_SEPARATION = 0.26


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Recorder(Node):
    """Records (receive time, x, y, heading) of one or two robots and can drive one."""

    def __init__(self, args):
        super().__init__('camera_measurement')
        self.args = args
        self.samples = {args.robot: []}
        names = [args.robot] + ([args.other] if args.other else [])
        for name in names:
            self.samples[name] = []
        if args.pose_type == 'mocap':
            # the lab's motion capture: one topic for all rigid bodies
            from robocup_team.mocap import message_class, topic_type
            type_name = ''
            deadline = time.monotonic() + 10.0
            while not type_name and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.01)
                type_name = topic_type(self, args.mocap_topic)
            if not type_name:
                raise RuntimeError(f'{args.mocap_topic} not found (ros2 topic list)')
            self.create_subscription(message_class(type_name), args.mocap_topic, self.on_mocap,
                                     qos_profile_sensor_data)
            self.get_logger().info(f'listening to {args.mocap_topic} ({type_name})')
        else:
            for name in names:
                topic = args.pose_topic.format(robot=name)
                msg_type = PoseStamped if args.pose_type == 'posestamped' else Pose
                self.create_subscription(msg_type, topic, lambda m, n=name: self.on_pose(n, m),
                                         qos_profile_sensor_data)
                self.get_logger().info(f'listening to {topic}')
        self.cmd_pub = None
        if args.mode in ('spin', 'straight', 'delay'):
            topic = args.cmd_topic.format(robot=args.robot)
            if args.cmd_type == 'twist':
                self.cmd_pub = self.create_publisher(Twist, topic, 10)
            else:
                self.cmd_pub = self.create_publisher(Float64MultiArray, topic, 10)
            self.get_logger().info(f'driving with {topic}')
        self.command_log = []          # (time, v, w)

    def on_mocap(self, msg):
        from robocup_team.mocap import tracked_bodies
        for name, pose in tracked_bodies(msg):
            if name in self.samples:
                self.samples[name].append((time.monotonic(), pose.position.x, pose.position.y,
                                           yaw_of(pose.orientation)))

    def on_pose(self, name, msg):
        pose = msg.pose if isinstance(msg, PoseStamped) else msg
        self.samples[name].append((time.monotonic(), pose.position.x, pose.position.y,
                                   yaw_of(pose.orientation)))

    def drive(self, v, w):
        if self.cmd_pub is None:
            return
        if self.args.cmd_type == 'twist':
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
        else:
            left = (v - w * WHEEL_SEPARATION / 2.0) / WHEEL_RADIUS
            right = (v + w * WHEEL_SEPARATION / 2.0) / WHEEL_RADIUS
            msg = Float64MultiArray(data=[float(left), float(right)])
        self.cmd_pub.publish(msg)
        self.command_log.append((time.monotonic(), v, w))

    def spin_for(self, seconds, v=0.0, w=0.0):
        """Processes messages for `seconds`, sending (v, w) at 20 Hz."""
        end = time.monotonic() + seconds
        next_cmd = 0.0
        while time.monotonic() < end:
            if self.cmd_pub is not None and time.monotonic() >= next_cmd:
                self.drive(v, w)
                next_cmd = time.monotonic() + 0.05
            rclpy.spin_once(self, timeout_sec=0.005)


# ------------------------------------------------------------------ analysis
def rate_and_gaps(samples):
    times = [s[0] for s in samples]
    gaps = [b - a for a, b in zip(times, times[1:])]
    if not gaps:
        return 'not enough samples'
    rate = len(gaps) / (times[-1] - times[0])
    return (f'rate {rate:.1f} Hz, mean gap {1000 * statistics.mean(gaps):.0f} ms, '
            f'longest gap {1000 * max(gaps):.0f} ms, gaps > 0.2 s: {sum(g > 0.2 for g in gaps)}')


def spread(samples):
    xs = [s[1] for s in samples]
    ys = [s[2] for s in samples]
    hs = [s[3] for s in samples]
    h0 = hs[0]
    hs = [wrap(h - h0) for h in hs]
    jumps = [math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(samples, samples[1:])]
    return (statistics.mean(xs), statistics.mean(ys), h0 + statistics.mean(hs),
            statistics.pstdev(xs), statistics.pstdev(ys), statistics.pstdev(hs),
            max(jumps) if jumps else 0.0)


def fit_circle(points):
    """Least-squares circle through points (Kasa fit): returns centre and radius."""
    n = len(points)
    sx = sum(p[0] for p in points) / n
    sy = sum(p[1] for p in points) / n
    u = [p[0] - sx for p in points]
    v = [p[1] - sy for p in points]
    suu = sum(a * a for a in u)
    svv = sum(b * b for b in v)
    suv = sum(a * b for a, b in zip(u, v))
    suuu = sum(a ** 3 for a in u)
    svvv = sum(b ** 3 for b in v)
    suvv = sum(a * b * b for a, b in zip(u, v))
    svuu = sum(b * a * a for a, b in zip(u, v))
    det = suu * svv - suv * suv
    if abs(det) < 1e-12:
        return sx, sy, 0.0
    uc = (0.5 * (suuu + suvv) * svv - 0.5 * (svvv + svuu) * suv) / det
    vc = (0.5 * (svvv + svuu) * suu - 0.5 * (suuu + suvv) * suv) / det
    radius = math.sqrt(uc * uc + vc * vc + (suu + svv) / n)
    return sx + uc, sy + vc, radius


def save_csv(name, samples):
    with open(name, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['time_s', 'x_m', 'y_m', 'heading_rad'])
        for s in samples:
            writer.writerow([f'{s[0]:.4f}', f'{s[1]:.4f}', f'{s[2]:.4f}', f'{s[3]:.4f}'])
    print(f'poses saved to {name}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['still', 'spin', 'straight', 'delay', 'pair', 'point'])
    ap.add_argument('--robot', default='robot5', help='name of the rigid body')
    ap.add_argument('--other', default='', help='second robot for "pair"')
    ap.add_argument('--time', type=float, default=15.0, help='recording time in s')
    ap.add_argument('--x', type=float, default=0.0, help='true x of the point for "point"')
    ap.add_argument('--y', type=float, default=0.0, help='true y of the point for "point"')
    ap.add_argument('--pose-topic', default='/model/{robot}/pose')
    ap.add_argument('--pose-type', choices=['pose', 'posestamped', 'mocap'], default='mocap',
                    help='mocap: the lab motion capture topic with all rigid bodies (default)')
    ap.add_argument('--mocap-topic', default='/mocap/rigid_bodies')
    ap.add_argument('--cmd-topic', default='/{robot}/wheel_velocity_controller/commands')
    ap.add_argument('--cmd-type', choices=['wheels', 'twist'], default='wheels',
                    help='wheels: Float64MultiArray [left, right] rad/s; twist: geometry_msgs/Twist')
    ap.add_argument('--speed', type=float, default=0.15, help='m/s for straight/delay')
    ap.add_argument('--turn', type=float, default=1.0, help='rad/s for spin')
    args = ap.parse_args()

    rclpy.init()
    node = Recorder(args)
    robot = args.robot
    try:
        print('waiting for poses ...')
        node.spin_for(2.0)
        if not node.samples[robot]:
            print(f'no poses received for {robot}: check --pose-topic / --pose-type '
                  f'(ros2 topic list, ros2 topic info -v <topic>)')
            return

        if args.mode in ('still', 'point'):
            node.samples[robot].clear()
            node.spin_for(args.time)
            s = node.samples[robot]
            mx, my, mh, dx, dy, dh, jump = spread(s)
            print(f'\n{robot}: {len(s)} poses in {args.time:.0f} s')
            print('  ' + rate_and_gaps(s))
            print(f'  mean position x {mx:.3f} m, y {my:.3f} m, heading {math.degrees(mh):.1f} deg')
            print(f'  NOISE (standard deviation): x {100 * dx:.2f} cm, y {100 * dy:.2f} cm, '
                  f'heading {math.degrees(dh):.2f} deg')
            print(f'  largest jump between two poses: {100 * jump:.1f} cm')
            if args.mode == 'point':
                err = math.hypot(mx - args.x, my - args.y)
                print(f'  ERROR to the true point ({args.x}, {args.y}): '
                      f'dx {100 * (mx - args.x):.1f} cm, dy {100 * (my - args.y):.1f} cm, '
                      f'distance {100 * err:.1f} cm')

        elif args.mode == 'pair':
            node.spin_for(args.time)
            a, b = node.samples[robot], node.samples[args.other]
            if not b:
                print(f'no poses for {args.other}')
                return
            ma, mb = spread(a), spread(b)
            d = math.hypot(ma[0] - mb[0], ma[1] - mb[1])
            print(f'\ncentre distance {robot} - {args.other}: {100 * d:.1f} cm '
                  f'(touching robots: 33.0 cm), difference {100 * (d - 0.33):+.1f} cm')
            save_csv(f'pair_{args.other}.csv', b)

        elif args.mode == 'spin':
            node.samples[robot].clear()
            node.spin_for(args.time, 0.0, args.turn)
            node.spin_for(1.0, 0.0, 0.0)
            s = node.samples[robot]
            cx, cy, r = fit_circle([(p[1], p[2]) for p in s])
            print(f'\nturning on the spot: reported positions lie on a circle of radius '
                  f'{100 * r:.1f} cm around ({cx:.3f}, {cy:.3f})')
            print('  ~0-1 cm: marker is at the robot centre; more: the marker is off-centre by '
                  'about this radius (or the robot does not turn on the spot exactly)')

        elif args.mode == 'straight':
            node.spin_for(1.0)
            start = list(node.samples[robot])
            node.samples[robot].clear()
            node.spin_for(0.5 / args.speed, args.speed, 0.0)
            node.spin_for(1.0, 0.0, 0.0)
            end = node.samples[robot][-10:]
            sx, sy, sh = spread(start[-10:])[:3]
            ex, ey = statistics.mean(p[1] for p in end), statistics.mean(p[2] for p in end)
            moved = math.hypot(ex - sx, ey - sy)
            direction = math.atan2(ey - sy, ex - sx)
            print(f'\ndrove {100 * moved:.1f} cm (commanded {50:.0f} cm)')
            print(f'  direction of motion {math.degrees(direction):.1f} deg, '
                  f'reported heading {math.degrees(sh):.1f} deg')
            print(f'  HEADING OFFSET: {math.degrees(wrap(sh - direction)):+.1f} deg '
                  f'(should be about 0)')
            if moved < 0.3:
                print('  the robot drove much less than commanded: check --cmd-topic / --cmd-type, '
                      'wheel slip or the speed limit')

        elif args.mode == 'delay':
            node.spin_for(3.0)
            still = node.samples[robot][-60:]
            sx, sy, _, dx, dy, _, _ = spread(still)
            threshold = max(0.01, 4.0 * max(dx, dy))
            node.samples[robot].clear()
            t_cmd = time.monotonic()
            node.spin_for(1.5, args.speed, 0.0)
            node.spin_for(0.5, 0.0, 0.0)
            moved = [p for p in node.samples[robot] if math.hypot(p[1] - sx, p[2] - sy) > threshold]
            if not moved:
                print('\nthe robot did not move: check --cmd-topic / --cmd-type')
            else:
                t_move = moved[0][0] - t_cmd
                t_threshold = threshold / args.speed
                print(f'\nfirst movement > {100 * threshold:.1f} cm seen after {1000 * t_move:.0f} ms')
                print(f'  minus the ~{1000 * t_threshold:.0f} ms it takes to drive that far: '
                      f'DELAY about {1000 * max(0.0, t_move - t_threshold):.0f} ms '
                      f'(camera + network + motor start-up)')
                print('  repeat a few times and use the average')

        save_csv(f'{args.mode}_{robot}.csv', node.samples[robot])
    finally:
        if node.cmd_pub is not None:
            for _ in range(5):
                node.drive(0.0, 0.0)
                time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
