"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Path planning around the forbidden penalty areas. The areas are
         rectangles, so the shortest way around them goes through their
         (slightly enlarged) corners. A small graph of start, goal and corners
         is searched with Dijkstra's algorithm every control step; only the
         first way-point is used, so the path follows the moving ball.
"""
import heapq
import math

from .field import Rectangle
from .parameters import CORNER_WALL_MARGIN, PATH_CLEARANCE, PATH_CORNER_PAD, SMALL_NUMBER

START_NODE = 0
GOAL_NODE = 1
NO_NODE = -1


def segment_crosses_rectangle(start_x, start_y, end_x, end_y, rectangle):
    """
    Summary: Does the segment start -> end pass through the inside of the rectangle?
    Input: segment end points, rectangle
    Output: True or False
    Additional info: Liang-Barsky clipping: the segment is cut by the four
                     borders; if a piece of it is left, it crosses the inside.
                     Touching a border does not count.
    """
    delta_x = end_x - start_x
    delta_y = end_y - start_y
    enter_fraction = 0.0
    leave_fraction = 1.0
    crosses = True
    # (direction component, distance to the border) for the four borders
    borders = ((-delta_x, start_x - (rectangle.x_min + SMALL_NUMBER)),
               (delta_x, (rectangle.x_max - SMALL_NUMBER) - start_x),
               (-delta_y, start_y - (rectangle.y_min + SMALL_NUMBER)),
               (delta_y, (rectangle.y_max - SMALL_NUMBER) - start_y))
    for direction, distance in borders:
        if abs(direction) < SMALL_NUMBER:
            # parallel to this border: outside of it means no crossing
            if distance < 0.0:
                crosses = False
        else:
            fraction = distance / direction
            if direction < 0.0:
                enter_fraction = max(enter_fraction, fraction)
            else:
                leave_fraction = min(leave_fraction, fraction)
    return crosses and leave_fraction - enter_fraction > SMALL_NUMBER


def plan_waypoint(field, areas, start_x, start_y, goal_x, goal_y, clearance=PATH_CLEARANCE):
    """
    Summary: First way-point of the shortest path from start to goal that keeps
             the robot centre `clearance` away from every forbidden area.
    Input: field, forbidden areas, start point, goal point, clearance
    Output: (x, y) of the way-point; the goal itself when the way is free
    Additional info: an area we are already standing in (at its edge) is
                     ignored, otherwise the robot could not leave it.
    """
    grown_areas = [Rectangle(area.x_min - clearance, area.y_min - clearance,
                             area.x_max + clearance, area.y_max + clearance) for area in areas]
    grown_areas = [area for area in grown_areas
                   if not (area.x_min < start_x < area.x_max and area.y_min < start_y < area.y_max)]

    def is_free(from_x, from_y, to_x, to_y):
        """
        Summary: Is the straight line between two points free of grown areas?
        Input: the two points
        Output: True or False
        Additional info: -
        """
        return not any(segment_crosses_rectangle(from_x, from_y, to_x, to_y, area)
                       for area in grown_areas)

    waypoint = (goal_x, goal_y)
    if not is_free(start_x, start_y, goal_x, goal_y):
        # graph nodes: start, goal and the corners of the grown areas
        nodes = [(start_x, start_y), (goal_x, goal_y)]
        for area in grown_areas:
            corners = ((area.x_min - PATH_CORNER_PAD, area.y_min - PATH_CORNER_PAD),
                       (area.x_min - PATH_CORNER_PAD, area.y_max + PATH_CORNER_PAD),
                       (area.x_max + PATH_CORNER_PAD, area.y_min - PATH_CORNER_PAD),
                       (area.x_max + PATH_CORNER_PAD, area.y_max + PATH_CORNER_PAD))
            for corner_x, corner_y in corners:
                if field.inside(corner_x, corner_y, CORNER_WALL_MARGIN):
                    nodes.append((corner_x, corner_y))
        previous = shortest_path(nodes, is_free)
        if previous[GOAL_NODE] != NO_NODE:
            # walk back from the goal to the node right after the start
            node = GOAL_NODE
            while previous[node] != START_NODE:
                node = previous[node]
            waypoint = nodes[node]
    return waypoint


def shortest_path(nodes, is_free):
    """
    Summary: Dijkstra's algorithm on the graph of nodes; two nodes are
             connected when the straight line between them is free.
    Input: list of node points (START_NODE first, GOAL_NODE second), is_free(a, b)
    Output: list `previous`: previous[i] is the node before i on the shortest
            path from the start (NO_NODE if i cannot be reached)
    Additional info: the search stops when the goal is taken from the queue.
    """
    node_count = len(nodes)
    distance = [math.inf] * node_count
    previous = [NO_NODE] * node_count
    distance[START_NODE] = 0.0
    queue = [(0.0, START_NODE)]
    goal_reached = False
    while queue and not goal_reached:
        node_distance, node = heapq.heappop(queue)
        goal_reached = node == GOAL_NODE
        if not goal_reached and node_distance <= distance[node]:
            node_x, node_y = nodes[node]
            for neighbour in range(GOAL_NODE, node_count):
                neighbour_x, neighbour_y = nodes[neighbour]
                if neighbour != node and is_free(node_x, node_y, neighbour_x, neighbour_y):
                    new_distance = node_distance + math.hypot(neighbour_x - node_x, neighbour_y - node_y)
                    if new_distance < distance[neighbour]:
                        distance[neighbour] = new_distance
                        previous[neighbour] = node
                        heapq.heappush(queue, (new_distance, neighbour))
    return previous
