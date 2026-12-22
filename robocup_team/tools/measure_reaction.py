#!/usr/bin/env python3
"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Where does the reaction delay of a robot come from?
         Sends a turn command (the robot turns on the spot for 2 s) and
         measures, from the moment of the command:
           1. when the robot's own WHEEL ODOMETRY shows the turn (on the Pi,
              no Wi-Fi): delay of driver + robot (e.g. a speed smoother),
           2. when the CAMERAS show the turn: the same plus the delay of the
              camera data over the Wi-Fi.
         The difference 2 - 1 is the camera data delay.

  Run it with the robot driver running and the attacker NOT running, with
  free space around the robot (it only turns on the spot):
    python3 measure_reaction.py --robot robot6
  Options: --cmd-topic (default /<ROBOT_NAMESPACE>/cmd_vel), --odom-topic
  (default: found automatically, any nav_msgs/msg/Odometry topic),
  --turn (rad/s, default 1.0), --repeat (default 3).
"""
import argparse
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

THRESHOLD_FACTOR = 0.3     # "moving" = turn rate above this part of the command


class ReactionNode(Node):
    """
    Summary: Sends the turn command and records odometry and camera turn rates.
    Additional info: members odom (list of (time, turn rate)), mocap (list of
                     (time, heading)), publisher.
    """

    def __init__(self, args):
        """
        Summary: Subscriptions and publisher.
        Input: command line arguments
        Output: -
        Additional info: -
        """
        super().__init__('reaction_measurement')
        self.args = args
        self.odom = []
        self.mocap = []
        self.publisher = self.create_publisher(Twist, args.cmd_topic, 10)
        self.get_logger().info(f'commands on {args.cmd_topic}')
        if args.odom_topic:
            self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
            self.get_logger().info(f'odometry from {args.odom_topic}')
        self.mocap_subscribed = False

    def subscribe_mocap(self):
        """
        Summary: Subscribes to the motion capture once its type is known.
        Input: -
        Output: True when subscribed
        Additional info: -
        """
        from robocup_team.mocap import message_class, topic_type
        type_name = topic_type(self, '/mocap/rigid_bodies')
        if not type_name:
            return False
        self.create_subscription(message_class(type_name), '/mocap/rigid_bodies', self.on_mocap,
                                 qos_profile_sensor_data)
        self.mocap_subscribed = True
        return True

    def on_odom(self, message):
        """
        Summary: Stores the turn rate measured by the wheels.
        Input: Odometry message
        Output: -
        Additional info: -
        """
        self.odom.append((time.monotonic(), message.twist.twist.angular.z))

    def on_mocap(self, message):
        """
        Summary: Stores the heading of our robot from the cameras.
        Input: RigidBodies message
        Output: -
        Additional info: -
        """
        from robocup_team.mocap import tracked_bodies
        for name, pose in tracked_bodies(message):
            if name == self.args.robot:
                q = pose.orientation
                heading = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.mocap.append((time.monotonic(), heading))

    def drive(self, turn, seconds):
        """
        Summary: Sends a turn command for some time (20 Hz) and processes messages.
        Input: turn rate (rad/s), seconds
        Output: -
        Additional info: -
        """
        end = time.monotonic() + seconds
        next_command = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_command:
                command = Twist()
                command.angular.z = float(turn)
                self.publisher.publish(command)
                next_command = time.monotonic() + 0.05
            rclpy.spin_once(self, timeout_sec=0.005)


def first_motion_odom(samples, start, turn):
    """
    Summary: Time from start until the odometry turn rate exceeds the threshold.
    Input: samples, start time, commanded turn
    Output: seconds or None
    Additional info: -
    """
    for sample_time, rate in samples:
        if sample_time > start and abs(rate) > THRESHOLD_FACTOR * abs(turn):
            return sample_time - start
    return None


def first_motion_mocap(samples, start, turn):
    """
    Summary: Time from start until the camera heading turns faster than the threshold.
    Input: samples (time, heading), start time, commanded turn
    Output: seconds or None
    Additional info: turn rate over 0.1 s windows.
    """
    after = [sample for sample in samples if sample[0] > start - 0.2]
    for index, (sample_time, heading) in enumerate(after):
        for later_time, later_heading in after[index + 1:]:
            if later_time - sample_time >= 0.1:
                change = math.atan2(math.sin(later_heading - heading), math.cos(later_heading - heading))
                rate = change / (later_time - sample_time)
                if sample_time > start and abs(rate) > THRESHOLD_FACTOR * abs(turn):
                    return sample_time - start
                break
    return None


def find_odom_topic(node):
    """
    Summary: Looks for an odometry topic of this robot.
    Input: node
    Output: topic name or ''
    Additional info: prefers one in the own namespace.
    """
    namespace = os.environ.get('ROBOT_NAMESPACE', '')
    candidates = [name for name, types in node.get_topic_names_and_types() if 'nav_msgs/msg/Odometry' in types]
    own = [name for name in candidates if namespace and name.startswith('/' + namespace + '/')]
    return (own or candidates or [''])[0]


def main():
    """
    Summary: Runs the measurement and prints the result.
    Input: command line arguments
    Output: -
    Additional info: -
    """
    namespace = os.environ.get('ROBOT_NAMESPACE', 'robot')
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', required=True, help='motion capture name, e.g. robot6')
    parser.add_argument('--cmd-topic', default=f'/{namespace}/cmd_vel')
    parser.add_argument('--odom-topic', default='')
    parser.add_argument('--turn', type=float, default=1.0)
    parser.add_argument('--repeat', type=int, default=3)
    args = parser.parse_args()
    rclpy.init()
    probe = Node('reaction_topic_search')
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.1)
    if not args.odom_topic:
        args.odom_topic = find_odom_topic(probe)
    probe.destroy_node()
    node = ReactionNode(args)
    if not args.odom_topic:
        node.get_logger().warn('no odometry topic found: only the camera delay is measured')
    for _ in range(20):
        if node.subscribe_mocap():
            break
        rclpy.spin_once(node, timeout_sec=0.2)
    node.drive(0.0, 1.0)
    results = []
    for number in range(args.repeat):
        turn = args.turn if number % 2 == 0 else -args.turn
        node.drive(0.0, 1.5)
        start = time.monotonic()
        node.drive(turn, 2.0)
        node.drive(0.0, 1.0)
        results.append((first_motion_odom(node.odom, start, turn), first_motion_mocap(node.mocap, start, turn)))
    node.drive(0.0, 0.5)
    print('\ncommand -> first turn seen (threshold 30 % of the commanded rate):')
    for number, (wheels, cameras) in enumerate(results, start=1):
        wheel_text = f'{1000 * wheels:.0f} ms' if wheels is not None else 'not seen'
        camera_text = f'{1000 * cameras:.0f} ms' if cameras is not None else 'not seen'
        print(f'  run {number}: wheels (odometry) {wheel_text:>9}   cameras {camera_text:>9}')
    wheel_times = [wheels for wheels, _ in results if wheels is not None]
    camera_times = [cameras for _, cameras in results if cameras is not None]
    if wheel_times and camera_times:
        wheel_mean = sum(wheel_times) / len(wheel_times)
        camera_mean = sum(camera_times) / len(camera_times)
        print(f'\n  robot + driver: {1000 * wheel_mean:.0f} ms   camera data on top: '
              f'{1000 * (camera_mean - wheel_mean):.0f} ms')
        print('  large robot + driver part: speed smoother / driver; large camera part: Wi-Fi / camera data')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
