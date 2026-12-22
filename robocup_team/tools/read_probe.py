#!/usr/bin/env python3
"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Guided measurement of the real field with the motion capture probe.
         It asks for one point after the other (goal posts, penalty area
         corners, wall corners, centre spot), averages the probe position for
         1 s at each point and writes measured_points.yaml for
         make_field_yaml.py. Usage (after sourcing ROS 2 and the workspace):
             python3 tools/read_probe.py --corners 8
         Hold the probe VERTICAL with the tip on the point: its marker is about
         30 cm above the floor, so a tilt of 1 degree moves the reading by 5 mm.
"""
import argparse
import math
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from robocup_team.mocap import message_class, topic_type, tracked_bodies

WAIT_FOR_TOPIC = 10.0         # s
SPIN_STEP = 0.01              # s
STEADY_LIMIT = 0.005          # m, repeat when the probe moved more than this while averaging
POINTS = [
    ('red_goal_post_1', 'RED goal (the goal the red team defends): first post, on the goal line'),
    ('red_goal_post_2', 'RED goal: second post'),
    ('blue_goal_post_1', 'BLUE goal: first post'),
    ('blue_goal_post_2', 'BLUE goal: second post'),
    ('red_penalty_front_1', 'RED penalty area: first FRONT corner (towards the middle of the field)'),
    ('red_penalty_front_2', 'RED penalty area: second FRONT corner'),
    ('blue_penalty_front_1', 'BLUE penalty area: first FRONT corner'),
    ('blue_penalty_front_2', 'BLUE penalty area: second FRONT corner'),
    ('centre_spot', 'CENTRE spot'),
]


class ProbeReader(Node):
    """
    Summary: Collects the probe position from the motion capture topic.
    Additional info: members probe_name, samples (list of [x, y, z]), recording.
    """

    def __init__(self, topic, probe_name):
        """
        Summary: Waits for the motion capture topic and subscribes to it.
        Input: topic name, name of the probe's rigid body
        Output: -
        Additional info: the message type is looked up on the running system.
        """
        super().__init__('probe_reader')
        self.probe_name = probe_name
        self.samples = []
        self.recording = False
        type_name = ''
        deadline = time.monotonic() + WAIT_FOR_TOPIC
        while not type_name and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=SPIN_STEP)
            type_name = topic_type(self, topic)
        if not type_name:
            raise RuntimeError(f'{topic} not found: is the motion capture running? (ros2 topic list)')
        self.create_subscription(message_class(type_name), topic, self.on_mocap, qos_profile_sensor_data)
        print(f'reading {topic} ({type_name}), probe "{probe_name}"')

    def on_mocap(self, message):
        """
        Summary: Stores the probe position while recording.
        Input: motion capture message
        Output: -
        Additional info: -
        """
        if self.recording:
            for name, pose in tracked_bodies(message):
                if name == self.probe_name:
                    self.samples.append([pose.position.x, pose.position.y, pose.position.z])

    def measure(self, duration):
        """
        Summary: Averages the probe position over `duration` seconds.
        Input: duration in s
        Output: ([x, y, z] mean, largest distance of a sample from the mean), or (None, 0) without samples
        Additional info: -
        """
        self.samples = []
        self.recording = True
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=SPIN_STEP)
        self.recording = False
        result = (None, 0.0)
        if self.samples:
            count = len(self.samples)
            mean = [sum(sample[axis] for sample in self.samples) / count for axis in range(3)]
            spread = max(math.hypot(sample[0] - mean[0], sample[1] - mean[1]) for sample in self.samples)
            result = ([round(value, 4) for value in mean], spread)
        return result


def ask_point(reader, description, duration):
    """
    Summary: Asks for one point until a good reading is taken.
    Input: reader, description of the point, averaging time
    Output: [x, y, z]
    Additional info: the reading is repeated if the probe was not seen or not steady.
    """
    point = None
    while point is None:
        input(f'\nPut the probe tip on the {description}, hold it vertical, press Enter ')
        mean, spread = reader.measure(duration)
        if mean is None:
            print('  the probe was not seen (hidden from the cameras?), again')
        elif spread > STEADY_LIMIT:
            print(f'  the probe moved {1000 * spread:.1f} mm while measuring, again')
        else:
            print(f'  x {mean[0]:.4f}  y {mean[1]:.4f}  z {mean[2]:.4f}')
            point = mean
    return point


def main():
    """
    Summary: The guided measurement.
    Input: command line options (see --help)
    Output: -
    Additional info: writes the measurement file at the end.
    """
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--topic', default='/mocap/rigid_bodies')
    parser.add_argument('--probe', default='probe1')
    parser.add_argument('--corners', type=int, default=8, help='number of wall corners (4 rectangle, 8 cut corners)')
    parser.add_argument('--time', type=float, default=1.0, help='averaging time per point in s')
    parser.add_argument('--output', default='tools/measured_points.yaml')
    args = parser.parse_args()

    rclpy.init()
    reader = ProbeReader(args.topic, args.probe)
    measured = {}
    try:
        for key, description in POINTS:
            measured[key] = ask_point(reader, description, args.time)
        print(f'\nNow the {args.corners} inner corners of the walls, in order around the field.')
        measured['boundary'] = [ask_point(reader, f'wall corner {number + 1} of {args.corners}', args.time)
                                for number in range(args.corners)]
        red = input('\nNames of the RED robots in the motion capture, comma separated (e.g. robot4,robot5,robot6): ')
        blue = input('Names of the BLUE robots, comma separated: ')
        measured['red_robots'] = [name.strip() for name in red.split(',') if name.strip()]
        measured['blue_robots'] = [name.strip() for name in blue.split(',') if name.strip()]
        with open(args.output, 'w') as output_file:
            output_file.write('# Probe readings [x, y, z] in the motion capture frame, made by tools/read_probe.py\n')
            yaml.safe_dump(measured, output_file, default_flow_style=None, sort_keys=False)
        print(f'\nwritten to {args.output}. Next:\n'
              f'  python3 tools/make_field_yaml.py {args.output} config/real_field.yaml')
    finally:
        reader.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
