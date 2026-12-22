"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Geometry of the field in the TEAM FRAME (penalty areas, goals, walls)
         and the conversion between the world frame and the team frame.
         Team frame: our goal is at x = -3 and we attack towards +x. For the red
         team it is the world frame; for the blue team the world turned by 180
         degrees. The field is symmetric under that turn, so every role is
         written only once and works for both teams.
"""
import math

import yaml

from .parameters import (BALL_AFTER_CONCEDING, FIELD_CLAMP_STEPS, FIELD_CORNER_SUM,
                         FIELD_HALF_LENGTH, FIELD_HALF_WIDTH, GOAL_HALF_WIDTH, OWN_PENALTY_AREA)


class Rectangle:
    """
    Summary: An axis-aligned rectangle (used for the penalty areas).
    Additional info: members x_min, y_min, x_max, y_max, the centre and the
                     half sizes.
    """

    def __init__(self, x_min, y_min, x_max, y_max):
        """
        Summary: Stores the corners and computes centre and half sizes.
        Input: x_min, y_min, x_max, y_max in m
        Output: -
        Additional info: -
        """
        self.x_min = x_min
        self.y_min = y_min
        self.x_max = x_max
        self.y_max = y_max
        self.center_x = 0.5 * (x_min + x_max)
        self.center_y = 0.5 * (y_min + y_max)
        self.half_size_x = 0.5 * (x_max - x_min)
        self.half_size_y = 0.5 * (y_max - y_min)

    def contains(self, x, y, margin=0.0):
        """
        Summary: Is the point inside the rectangle grown by `margin`?
        Input: point (x, y), margin in m
        Output: True or False
        Additional info: -
        """
        inside_x = self.x_min - margin <= x <= self.x_max + margin
        inside_y = self.y_min - margin <= y <= self.y_max + margin
        return inside_x and inside_y

    def signed_distance(self, x, y):
        """
        Summary: Signed distance from a point to the rectangle border.
        Input: point (x, y)
        Output: (distance, normal_x, normal_y). distance > 0 outside, < 0
                inside; the normal points outwards (the direction in which the
                distance grows fastest).
        Additional info: used for the "no entering the penalty area" rules:
                         a robot touches the area when the distance of its
                         centre is smaller than its radius.
        """
        relative_x = x - self.center_x
        relative_y = y - self.center_y
        side_x = 1.0 if relative_x >= 0.0 else -1.0
        side_y = 1.0 if relative_y >= 0.0 else -1.0
        excess_x = abs(relative_x) - self.half_size_x
        excess_y = abs(relative_y) - self.half_size_y
        if excess_x > 0.0 or excess_y > 0.0:
            # outside: distance to the nearest point of the border
            outside_x = max(excess_x, 0.0)
            outside_y = max(excess_y, 0.0)
            distance = math.hypot(outside_x, outside_y)
            result = (distance, side_x * outside_x / distance, side_y * outside_y / distance)
        elif excess_x > excess_y:
            # inside, closest to a left or right border
            result = (excess_x, side_x, 0.0)
        else:
            # inside, closest to a lower or upper border
            result = (excess_y, 0.0, side_y)
        return result


class Field:
    """
    Summary: The field in the team frame.
    Additional info: members half_length, half_width, corner_sum (the cut
                     corners: |x| + |y| <= corner_sum), goal_half_width,
                     own_penalty_area, enemy_penalty_area, own_goal_center,
                     enemy_goal_center, ball_after_conceding.
    """

    def __init__(self, half_length=FIELD_HALF_LENGTH, half_width=FIELD_HALF_WIDTH,
                 corner_sum=FIELD_CORNER_SUM, goal_half_width=GOAL_HALF_WIDTH,
                 own_penalty_area=OWN_PENALTY_AREA, ball_after_conceding=BALL_AFTER_CONCEDING):
        """
        Summary: Builds the field from its sizes.
        Input: half_length, half_width, corner_sum, goal_half_width,
               own_penalty_area (x_min, y_min, x_max, y_max), ball_after_conceding
        Output: -
        Additional info: the enemy penalty area is ours turned by 180 degrees.
        """
        self.half_length = half_length
        self.half_width = half_width
        self.corner_sum = corner_sum
        self.goal_half_width = goal_half_width
        self.own_penalty_area = Rectangle(*own_penalty_area)
        self.enemy_penalty_area = Rectangle(-own_penalty_area[2], -own_penalty_area[3],
                                            -own_penalty_area[0], -own_penalty_area[1])
        self.own_goal_center = (-half_length, 0.0)
        self.enemy_goal_center = (half_length, 0.0)
        self.ball_after_conceding = ball_after_conceding

    @classmethod
    def from_yaml(cls, path):
        """
        Summary: Reads the field from a field file (robocup_sim/config/field.yaml,
                 or config/real_field.yaml for the real field).
        Input: path of the yaml file
        Output: a Field
        Additional info: the red entries are used, because for red the team
                         frame is the world frame.
        """
        with open(path) as yaml_file:
            parameters = yaml.safe_load(yaml_file)['/**']['ros__parameters']
        boundary = parameters['field']['boundary']
        corners_x = boundary[0::2]
        corners_y = boundary[1::2]
        red = parameters['red']
        goal_line = red['goal_line']
        # the goal lines define the length (on a real field the walls may be
        # a little further out than the goal lines)
        half_length = abs(goal_line[0])
        half_width = max(abs(value) for value in corners_y)
        # the cut corners: e.g. the vertex (2.3, 2.5) lies on |x| + |y| = corner_sum
        corner_sum = max(abs(x) + abs(y) for x, y in zip(corners_x, corners_y))
        goal_half_width = 0.5 * abs(goal_line[3] - goal_line[1])
        return cls(half_length, half_width, corner_sum, goal_half_width,
                   tuple(red['penalty_area']), tuple(red['ball_after_conceding']))

    def set_goal_width(self, width):
        """
        Summary: Changes the width of both goals (rule change of 22.12.2026).
        Input: width between the posts in m; 0 = keep the one of the field file
        Output: -
        Additional info: the goals stay centred.
        """
        if width > 0.0:
            self.goal_half_width = 0.5 * width

    def scale_penalty_areas(self, depth_scale, width_scale):
        """
        Summary: Makes both penalty areas smaller (rule change of 22.12.2026).
        Input: depth_scale (away from the goal line), width_scale (along the
               goal line); 1.0 = as in the field file, 0.5 = half
        Output: -
        Additional info: the areas stay at the goal line and centred on their
                         middle line, so the field file needs no change.
        """
        area = self.own_penalty_area
        x_max = area.x_min + depth_scale * (area.x_max - area.x_min)
        half_width = width_scale * area.half_size_y
        y_min, y_max = area.center_y - half_width, area.center_y + half_width
        self.own_penalty_area = Rectangle(area.x_min, y_min, x_max, y_max)
        self.enemy_penalty_area = Rectangle(-x_max, -y_max, -area.x_min, -y_min)

    def wall_distance(self, x, y):
        """
        Summary: Distance from a point to the nearest wall.
        Input: point (x, y)
        Output: (distance, normal_x, normal_y); the normal points into the
                field. A negative distance means the point is outside.
        Additional info: walls: x = +-half_length, y = +-half_width and the
                         four cut corners.
        """
        side_x = 1.0 if x >= 0.0 else -1.0
        side_y = 1.0 if y >= 0.0 else -1.0
        diagonal = 1.0 / math.sqrt(2.0)
        candidates = [(self.half_length - x, -1.0, 0.0),
                      (self.half_length + x, 1.0, 0.0),
                      (self.half_width - y, 0.0, -1.0),
                      (self.half_width + y, 0.0, 1.0),
                      ((self.corner_sum - abs(x) - abs(y)) * diagonal, -side_x * diagonal, -side_y * diagonal)]
        return min(candidates, key=lambda candidate: candidate[0])

    def inside(self, x, y, margin=0.0):
        """
        Summary: Is the point inside the field, at least `margin` from every wall?
        Input: point (x, y), margin in m
        Output: True or False
        Additional info: -
        """
        return self.wall_distance(x, y)[0] >= margin

    def clamp_inside(self, x, y, margin):
        """
        Summary: Moves a point into the field, at least `margin` from the walls.
        Input: point (x, y), margin in m
        Output: the moved point (x, y)
        Additional info: each step pushes the point away from the nearest wall;
                         a few steps also handle the corners.
        """
        step = 0
        done = False
        while step < FIELD_CLAMP_STEPS and not done:
            distance, normal_x, normal_y = self.wall_distance(x, y)
            done = distance >= margin
            if not done:
                x += (margin - distance) * normal_x
                y += (margin - distance) * normal_y
            step += 1
        return x, y


class TeamFrame:
    """
    Summary: Conversion between the world frame and the team frame.
    Additional info: members team ('red' or 'blue') and direction (+1 or -1).
    """

    def __init__(self, team):
        """
        Summary: Stores the team.
        Input: team name, 'red' or 'blue'
        Output: -
        Additional info: red plays towards +x in the world, blue towards -x.
        """
        self.team = team
        self.direction = 1.0 if team == 'red' else -1.0

    def pose_to_team(self, x, y, heading):
        """
        Summary: World pose -> team pose.
        Input: x, y, heading in the world frame
        Output: x, y, heading in the team frame
        Additional info: for blue: x -> -x, y -> -y, heading -> heading + pi.
        """
        result = (x, y, heading)
        if self.direction < 0.0:
            turned_heading = (heading + 2.0 * math.pi) % (2.0 * math.pi) - math.pi
            result = (-x, -y, turned_heading)
        return result

    def point_to_team(self, x, y):
        """
        Summary: World point -> team point.
        Input: x, y in the world frame
        Output: x, y in the team frame
        Additional info: -
        """
        return self.direction * x, self.direction * y

    def point_to_world(self, x, y):
        """
        Summary: Team point -> world point.
        Input: x, y in the team frame
        Output: x, y in the world frame
        Additional info: the turn by 180 degrees is its own inverse.
        """
        return self.direction * x, self.direction * y
