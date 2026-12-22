"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Small 2-D (two-dimensional) vector helpers on plain numbers: angle
         wrapping, limiting, unit vectors, dot and cross products, distance of a
         point to a segment.
"""
import math

from .parameters import SMALL_NUMBER


def wrap_angle(angle):
    """
    Summary: Brings an angle into the range [-pi, pi).
    Input: angle in rad
    Output: the same angle in [-pi, pi)
    Additional info: used for every heading error, so the robot always turns
                     the short way.
    """
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value, lower_limit, upper_limit):
    """
    Summary: Limits a value to [lower_limit, upper_limit].
    Input: value, lower_limit, upper_limit
    Output: the limited value
    Additional info: -
    """
    return min(max(value, lower_limit), upper_limit)


def sign(value):
    """
    Summary: Sign of a number.
    Input: value
    Output: 1.0, -1.0 or 0.0
    Additional info: -
    """
    result = 0.0
    if value > 0.0:
        result = 1.0
    elif value < 0.0:
        result = -1.0
    return result


def unit_vector(x, y):
    """
    Summary: Vector of length 1 in the direction of (x, y).
    Input: x, y components
    Output: (x, y) of the unit vector
    Additional info: returns (1, 0) for a zero vector, so it never divides by 0.
    """
    length = math.hypot(x, y)
    result = (1.0, 0.0)
    if length > SMALL_NUMBER:
        result = (x / length, y / length)
    return result


def dot_product(ax, ay, bx, by):
    """
    Summary: Dot product a . b of two 2-D vectors.
    Input: components of a and b
    Output: a . b
    Additional info: with b a unit vector, it is the length of a along b.
    """
    return ax * bx + ay * by


def cross_product(ax, ay, bx, by):
    """
    Summary: z component of the cross product a x b of two 2-D vectors.
    Input: components of a and b
    Output: a x b (z)
    Additional info: with a a unit vector, it is the signed distance of b from
                     the line along a (positive on the left side).
    """
    return ax * by - ay * bx


def distance_point_to_segment(start_x, start_y, end_x, end_y, point_x, point_y):
    """
    Summary: Distance from a point to the segment start -> end.
    Input: the segment end points and the point
    Output: the distance in m
    Additional info: the point is projected on the segment; the projection is
                     kept between the two end points.
    """
    segment_x = end_x - start_x
    segment_y = end_y - start_y
    length_squared = segment_x * segment_x + segment_y * segment_y
    # position of the projection along the segment, 0 = start, 1 = end
    fraction = 0.0
    if length_squared > SMALL_NUMBER:
        fraction = ((point_x - start_x) * segment_x + (point_y - start_y) * segment_y) / length_squared
        fraction = clamp(fraction, 0.0, 1.0)
    closest_x = start_x + fraction * segment_x
    closest_y = start_y + fraction * segment_y
    return math.hypot(closest_x - point_x, closest_y - point_y)
