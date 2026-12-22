#!/usr/bin/env python3
"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Turns probe measurements of the real playing field into the field file
         the robots read (same format as robocup_sim/config/field.yaml), and
         computes the transform from the camera frame to the field frame.
         Usage:
             python3 make_field_yaml.py measured_points.yaml ../config/real_field.yaml
         measured_points.yaml holds the probe readings [x, y, z] in the camera
         frame (see measured_points_example.yaml). The field frame of the
         robots has its origin at the centre of the field, the x axis points
         from the red goal to the blue goal, the y axis to the left.
"""
import math
import sys

import yaml

GOAL_BOX_DEPTH = 0.445            # not used by robocup_team, only kept for the file format
START_GAP = 0.2                   # start poses: 0.2 m in front of the own penalty area
START_SPACING = 0.7               # start poses: 0.7 m apart
BALL_AFTER_CONCEDING_X = 0.5      # the referee puts the ball 0.5 m from the centre
CHECK_TOLERANCE = 0.03            # warn when the two halves differ by more than 3 cm
ROTATION_TOLERANCE = math.radians(1.0)
DECIMALS = 3
DEFAULT_RED_ROBOTS = ['red_1', 'red_2', 'red_3']
DEFAULT_BLUE_ROBOTS = ['blue_1', 'blue_2', 'blue_3']


def mean_point(points):
    """
    Summary: Mean of a list of points.
    Input: list of [x, y, ...]
    Output: (x, y)
    Additional info: z is ignored.
    """
    return (sum(point[0] for point in points) / len(points),
            sum(point[1] for point in points) / len(points))


def is_point(value):
    """
    Summary: Is the value a measured point [x, y] or [x, y, z]?
    Input: any value from the measurement file
    Output: True or False
    Additional info: the robot name lists are not points.
    """
    return isinstance(value, list) and len(value) >= 2 and all(isinstance(item, (int, float)) for item in value)


class FieldFrame:
    """
    Summary: Camera frame -> field frame.
    Additional info: members origin_x, origin_y (field centre in camera
                     coordinates) and rotation (direction of the field x axis
                     in camera coordinates, rad).
    """

    def __init__(self, red_goal, blue_goal):
        """
        Summary: The field frame from the two goal centres.
        Input: red and blue goal centre (x, y) in camera coordinates
        Output: -
        Additional info: origin = middle between the goals, x axis = red goal -> blue goal.
        """
        self.origin_x = 0.5 * (red_goal[0] + blue_goal[0])
        self.origin_y = 0.5 * (red_goal[1] + blue_goal[1])
        self.rotation = math.atan2(blue_goal[1] - red_goal[1], blue_goal[0] - red_goal[0])

    def to_field(self, point):
        """
        Summary: One point from camera coordinates to field coordinates.
        Input: [x, y, ...] in camera coordinates
        Output: (x, y) in field coordinates
        Additional info: the same formula as PlayerNode.to_field_frame.
        """
        shifted_x = point[0] - self.origin_x
        shifted_y = point[1] - self.origin_y
        cosine = math.cos(self.rotation)
        sine = math.sin(self.rotation)
        return cosine * shifted_x + sine * shifted_y, -sine * shifted_x + cosine * shifted_y


def rounded(values):
    """
    Summary: Rounds numbers for the yaml file.
    Input: list of numbers
    Output: list of numbers rounded to mm
    Additional info: -
    """
    return [round(value, DECIMALS) for value in values]


def warn_if(condition, text):
    """
    Summary: Prints a warning.
    Input: condition, text
    Output: -
    Additional info: -
    """
    if condition:
        print('  WARNING: ' + text)


def main():
    """
    Summary: Reads the measurements, prints the checks and the transform, writes the field file.
    Input: command line: measured_points.yaml [output.yaml]
    Output: -
    Additional info: the field is made symmetric (both halves averaged),
                     because the robots assume a symmetric field.
    """
    input_path = sys.argv[1] if len(sys.argv) > 1 else 'measured_points.yaml'
    output_path = sys.argv[2] if len(sys.argv) > 2 else 'real_field.yaml'
    with open(input_path) as input_file:
        measured = yaml.safe_load(input_file)

    # ---- the field frame from the goals
    red_goal = mean_point([measured['red_goal_post_1'], measured['red_goal_post_2']])
    blue_goal = mean_point([measured['blue_goal_post_1'], measured['blue_goal_post_2']])
    frame = FieldFrame(red_goal, blue_goal)

    # ---- all points in the field frame
    red_posts = [frame.to_field(measured[key]) for key in ('red_goal_post_1', 'red_goal_post_2')]
    blue_posts = [frame.to_field(measured[key]) for key in ('blue_goal_post_1', 'blue_goal_post_2')]
    red_front = [frame.to_field(measured[key]) for key in ('red_penalty_front_1', 'red_penalty_front_2')]
    blue_front = [frame.to_field(measured[key]) for key in ('blue_penalty_front_1', 'blue_penalty_front_2')]
    boundary = [frame.to_field(point) for point in measured['boundary']]

    # ---- sizes, averaged over both halves
    half_length = 0.5 * math.hypot(blue_goal[0] - red_goal[0], blue_goal[1] - red_goal[1])
    red_goal_half = 0.5 * abs(red_posts[0][1] - red_posts[1][1])
    blue_goal_half = 0.5 * abs(blue_posts[0][1] - blue_posts[1][1])
    goal_half_width = 0.5 * (red_goal_half + blue_goal_half)
    red_depth = sum(half_length + point[0] for point in red_front) / len(red_front)
    blue_depth = sum(half_length - point[0] for point in blue_front) / len(blue_front)
    penalty_depth = 0.5 * (red_depth + blue_depth)
    red_area_half = sum(abs(point[1]) for point in red_front) / len(red_front)
    blue_area_half = sum(abs(point[1]) for point in blue_front) / len(blue_front)
    penalty_half_width = 0.5 * (red_area_half + blue_area_half)

    # ---- report
    print('\nCamera frame -> field frame (put these into config/real_robot.yaml):')
    print(f'  frame_origin_x: {frame.origin_x:.4f}')
    print(f'  frame_origin_y: {frame.origin_y:.4f}')
    print(f'  frame_rotation: {frame.rotation:.4f}   # {math.degrees(frame.rotation):.2f} deg')
    if math.hypot(frame.origin_x, frame.origin_y) < CHECK_TOLERANCE and abs(frame.rotation) < ROTATION_TOLERANCE:
        print('  -> the camera system already uses the field frame: all three can stay 0')
    print('\nField (field frame, both halves averaged):')
    print(f'  goal line at x = +-{half_length:.3f} m, goal half width {goal_half_width:.3f} m')
    print(f'  penalty area depth {penalty_depth:.3f} m, half width {penalty_half_width:.3f} m')
    print('\nChecks:')
    warn_if(abs(red_goal_half - blue_goal_half) > CHECK_TOLERANCE,
            f'the goals differ in width: red {2 * red_goal_half:.3f} m, blue {2 * blue_goal_half:.3f} m')
    warn_if(abs(red_depth - blue_depth) > CHECK_TOLERANCE,
            f'the penalty areas differ in depth: red {red_depth:.3f} m, blue {blue_depth:.3f} m')
    warn_if(abs(red_area_half - blue_area_half) > CHECK_TOLERANCE,
            f'the penalty areas differ in width: red {2 * red_area_half:.3f} m, blue {2 * blue_area_half:.3f} m')
    boundary_length = max(abs(point[0]) for point in boundary)
    warn_if(abs(boundary_length - half_length) > CHECK_TOLERANCE,
            f'the end walls (x = +-{boundary_length:.3f}) are not on the goal lines (x = +-{half_length:.3f})')
    if 'centre_spot' in measured:
        centre = frame.to_field(measured['centre_spot'])
        print(f'  centre spot in the field frame: ({centre[0]:.3f}, {centre[1]:.3f}) (should be about 0, 0)')
    points = [point for key, point in measured.items() if key != 'boundary' and is_point(point)]
    heights = [point[2] for point in points + list(measured['boundary']) if len(point) > 2]
    if heights:
        print(f'  z of all points: {min(heights):.3f} .. {max(heights):.3f} m')
        warn_if(max(heights) - min(heights) > CHECK_TOLERANCE,
                'the heights differ a lot: the probe was not held the same way, or the floor is not flat')

    # ---- the field file
    front_x = -half_length + penalty_depth
    start_x = front_x + START_GAP
    red_robots = measured.get('red_robots', DEFAULT_RED_ROBOTS)
    blue_robots = measured.get('blue_robots', DEFAULT_BLUE_ROBOTS)
    boundary_values = [value for point in boundary for value in point]
    field = {'/**': {'ros__parameters': {
        'field': {'boundary': rounded(boundary_values)},
        'red': {
            'robots': red_robots,
            'start_poses': rounded([start_x, START_SPACING, 0.0, start_x, 0.0, 0.0,
                                    start_x, -START_SPACING, 0.0]),
            'goal_line': rounded([-half_length, -goal_half_width, -half_length, goal_half_width]),
            'goal_box': rounded([-half_length - GOAL_BOX_DEPTH, -goal_half_width, -half_length, goal_half_width]),
            'penalty_area': rounded([-half_length, -penalty_half_width, front_x, penalty_half_width]),
            'ball_after_conceding': [-BALL_AFTER_CONCEDING_X, 0.0]},
        'blue': {
            'robots': blue_robots,
            'start_poses': rounded([-start_x, -START_SPACING, math.pi, -start_x, 0.0, math.pi,
                                    -start_x, START_SPACING, math.pi]),
            'goal_line': rounded([half_length, -goal_half_width, half_length, goal_half_width]),
            'goal_box': rounded([half_length, -goal_half_width, half_length + GOAL_BOX_DEPTH, goal_half_width]),
            'penalty_area': rounded([-front_x, -penalty_half_width, half_length, penalty_half_width]),
            'ball_after_conceding': [BALL_AFTER_CONCEDING_X, 0.0]},
    }}}
    with open(output_path, 'w') as output_file:
        output_file.write('# Real playing field, made by tools/make_field_yaml.py from probe measurements.\n'
                          '# Field frame: origin at the field centre, x from the red goal to the blue goal.\n')
        yaml.safe_dump(field, output_file, default_flow_style=None, sort_keys=False)
    print(f'\nfield file written to {output_path}')


if __name__ == '__main__':
    main()
