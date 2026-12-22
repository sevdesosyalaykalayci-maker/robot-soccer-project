"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Low-level motion of a differential-drive robot:
         - controllers that return (v, w): forward speed in m/s and turning
           speed in rad/s (go to a point, turn to a heading),
         - the safety filter that every command passes (no collisions we are
           responsible for, no entering a forbidden penalty area),
         - the driver (acceleration limits, wheel kinematics),
         - stuck detection.
         Wheel kinematics: w_left = (v - w L / 2) / r, w_right = (v + w L / 2) / r
         with L the wheel separation and r the wheel radius.
"""
import math

from .geom import clamp, dot_product, wrap_angle
from .parameters import (AREA_BRAKE_DECELERATION, AREA_INFLUENCE_DISTANCE, AREA_MARGIN,
                         BACK_OFF_SPEED, BACK_OFF_TIME, BACK_OFF_TURN_SPEED, ESCAPE_SPEED,
                         ESCAPE_THRESHOLD, ESCAPE_TURN_GAIN, FREEZE_DISTANCE, FREEZE_ENEMY_SPEED,
                         GOTO_SLOW_RADIUS, GOTO_TOLERANCE, GOTO_TURN_GAIN, LOOP_LATENCY,
                         MAX_ACCELERATION, MAX_ANGULAR_ACCELERATION, MAX_ANGULAR_SPEED,
                         MAX_DECELERATION, MAX_LINEAR_SPEED, MAX_WHEEL_SPEED, MOVING_AWAY_SPEED,
                         ROBOT_APPROACH_GAIN, ROBOT_INFLUENCE_DISTANCE, ROBOT_RADIUS,
                         ROBOT_STOP_DISTANCE, SHOT_AREA_MARGIN, SMALL_NUMBER, STUCK_ACTUAL_SPEED,
                         STUCK_COMMAND_SPEED, STUCK_TIME, TURN_GAIN, TURN_TOLERANCE,
                         WALL_APPROACH_GAIN, WALL_INFLUENCE_DISTANCE, WALL_MARGIN,
                         WALL_MIN_APPROACH_SPEED, WHEEL_RADIUS, WHEEL_SEPARATION)


# ================================================================ kinematics
def wheels_from_speeds(linear_speed, angular_speed):
    """
    Summary: Inverse kinematics of the differential drive.
    Input: linear_speed v (m/s), angular_speed w (rad/s)
    Output: (left wheel, right wheel) speeds in rad/s
    Additional info: if a wheel would exceed MAX_WHEEL_SPEED, both wheels are
                     scaled down together, so the curvature of the path stays
                     the same.
    """
    left_wheel = (linear_speed - angular_speed * WHEEL_SEPARATION / 2.0) / WHEEL_RADIUS
    right_wheel = (linear_speed + angular_speed * WHEEL_SEPARATION / 2.0) / WHEEL_RADIUS
    fastest_wheel = max(abs(left_wheel), abs(right_wheel))
    if fastest_wheel > MAX_WHEEL_SPEED:
        scale = MAX_WHEEL_SPEED / fastest_wheel
        left_wheel = left_wheel * scale
        right_wheel = right_wheel * scale
    return left_wheel, right_wheel


def speeds_from_wheels(left_wheel, right_wheel):
    """
    Summary: Forward kinematics of the differential drive.
    Input: left and right wheel speed in rad/s
    Output: (v in m/s, w in rad/s)
    Additional info: v = r (w_l + w_r) / 2, w = r (w_r - w_l) / L. Used to send
                     the command as a Twist (cmd_vel) to the real robots.
    """
    return (WHEEL_RADIUS * (left_wheel + right_wheel) / 2.0,
            WHEEL_RADIUS * (right_wheel - left_wheel) / WHEEL_SEPARATION)


# =============================================================== controllers
def goto(track, target_x, target_y, max_speed=MAX_LINEAR_SPEED, reverse_allowed=False,
         turn_gain=GOTO_TURN_GAIN, slow_radius=GOTO_SLOW_RADIUS, tolerance=GOTO_TOLERANCE):
    """
    Summary: Drives the robot to a point.
    Input: track (our pose), target point, max_speed, reverse_allowed,
           turn_gain, slow_radius (start slowing down this far from the
           target), tolerance (target reached)
    Output: (v, w)
    Additional info: with rho the distance and alpha the heading error to the
                     target:  w = turn_gain * alpha,
                     v = max_speed * cos(alpha)^2 * min(1, rho / slow_radius).
                     So the robot turns first and drives when it faces the
                     target. With reverse_allowed it drives backwards when the
                     target is behind it (quicker than turning round).
    """
    delta_x = target_x - track.x
    delta_y = target_y - track.y
    distance = math.hypot(delta_x, delta_y)
    linear_speed = 0.0
    angular_speed = 0.0
    if distance >= tolerance:
        heading_error = wrap_angle(math.atan2(delta_y, delta_x) - track.heading)
        direction = 1.0
        # target behind us: drive backwards
        if reverse_allowed and abs(heading_error) > math.pi / 2.0:
            heading_error = wrap_angle(heading_error + math.pi)
            direction = -1.0
        angular_speed = clamp(turn_gain * heading_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
        facing = max(0.0, math.cos(heading_error))
        slow_down = min(1.0, distance / slow_radius)
        linear_speed = direction * max_speed * facing * facing * slow_down
    return linear_speed, angular_speed


def turn_to(track, wanted_heading, turn_gain=TURN_GAIN, tolerance=TURN_TOLERANCE):
    """
    Summary: Turns the robot on the spot to a heading.
    Input: track (our pose), wanted_heading (rad), turn_gain, tolerance
    Output: (v, w) with v = 0
    Additional info: w = turn_gain * heading error.
    """
    heading_error = wrap_angle(wanted_heading - track.heading)
    angular_speed = 0.0
    if abs(heading_error) >= tolerance:
        angular_speed = clamp(turn_gain * heading_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
    return 0.0, angular_speed


def limit_approach(linear_speed, towards_component, max_approach_speed):
    """
    Summary: Limits how fast we move towards something.
    Input: linear_speed v, towards_component (cosine between our heading and
           the direction to the thing), max_approach_speed (>= 0)
    Output: the limited linear speed
    Additional info: v * towards_component is our approach speed. Moving away
                     is never limited.
    """
    limited_speed = linear_speed
    approach_speed = linear_speed * towards_component
    if approach_speed > max_approach_speed and abs(towards_component) > SMALL_NUMBER:
        limited_speed = max_approach_speed / towards_component
    return limited_speed


# ============================================================= safety filter
class SafetyFilter:
    """
    Summary: Checks every command before it goes to the wheels.
    Additional info:
      Rules 2/3 (collisions): the robot that moves towards the other is
        responsible. Our approach speed towards any robot closer than
        ROBOT_INFLUENCE_DISTANCE is limited to
        ROBOT_APPROACH_GAIN * (distance - ROBOT_STOP_DISTANCE), so it is zero
        before contact. If an enemy comes at us, we stand still (a robot that
        stands still is never responsible).
      Rules 4/5 (penalty areas): the approach speed towards a forbidden area
        is limited to sqrt(2 * deceleration * distance): the robot can always
        brake before the edge. If it is already inside the margin, it drives
        out.
      Walls: the same kind of limit, only to avoid ramming them.
      Members: field, the margins and gains (see parameters.py), last_reason.
    """

    def __init__(self, field, stop_distance=ROBOT_STOP_DISTANCE, area_margin=AREA_MARGIN,
                 shot_area_margin=SHOT_AREA_MARGIN, area_deceleration=AREA_BRAKE_DECELERATION,
                 latency=LOOP_LATENCY, ignore_robots=False, freeze=True):
        """
        Summary: Stores the field and the tunable values.
        Input: field, stop_distance, area_margin, shot_area_margin,
               area_deceleration, latency, ignore_robots
        Output: -
        Additional info: ignore_robots is only used by the careless test
                         opponent.
        """
        self.field = field
        self.stop_distance = stop_distance
        self.area_margin = area_margin
        self.shot_area_margin = shot_area_margin
        self.margin = area_margin
        self.area_deceleration = area_deceleration
        self.latency = latency
        self.ignore_robots = ignore_robots
        self.freeze = freeze                # stand still when an enemy comes at us
        self.last_reason = ''

    def deepest_area(self, x, y, areas):
        """
        Summary: The forbidden area we are closest to (or deepest in).
        Input: our position, list of forbidden areas
        Output: (clearance, normal_x, normal_y): clearance = distance of our
                edge to the area minus the margin; the normal points out of it
        Additional info: -
        """
        result = (math.inf, 0.0, 0.0)
        for area in areas:
            distance, normal_x, normal_y = area.signed_distance(x, y)
            clearance = distance - ROBOT_RADIUS - self.margin
            if clearance < result[0]:
                result = (clearance, normal_x, normal_y)
        return result

    def apply(self, world, linear_speed, angular_speed, areas, shooting=False):
        """
        Summary: Makes a command safe.
        Input: world, the command (v, w), the forbidden areas of this role,
               shooting (True while the attacker pushes the ball)
        Output: the safe command (v, w); self.last_reason tells what changed
                it ('area', 'robot', 'freeze', 'escape_area' or '')
        Additional info: while shooting the area margin is smaller, so the
                         push lasts until the very edge of the enemy area and
                         the ball gets the most speed.
        """
        if shooting:
            self.margin = self.shot_area_margin
        else:
            self.margin = self.area_margin
        me = world.my_track()
        heading_x = math.cos(me.heading)
        heading_y = math.sin(me.heading)
        self.last_reason = ''

        # ---- already inside an area margin: drive out (forwards or backwards)
        clearance, normal_x, normal_y = self.deepest_area(me.x, me.y, areas)
        escaping = clearance < -ESCAPE_THRESHOLD
        if escaping:
            forwards = dot_product(heading_x, heading_y, normal_x, normal_y) >= 0.0
            if forwards:
                out_heading = math.atan2(normal_y, normal_x)
                out_speed = ESCAPE_SPEED
            else:
                out_heading = math.atan2(-normal_y, -normal_x)
                out_speed = -ESCAPE_SPEED
            heading_error = wrap_angle(out_heading - me.heading)
            linear_speed = out_speed * max(0.0, math.cos(heading_error))
            angular_speed = clamp(ESCAPE_TURN_GAIN * heading_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
        else:
            linear_speed = self.limit_for_areas(me, heading_x, heading_y, linear_speed, areas)

        # ---- walls
        linear_speed = self.limit_for_walls(me, heading_x, heading_y, linear_speed)

        # ---- other robots (also while escaping from an area)
        if not self.ignore_robots:
            linear_speed = self.limit_for_robots(world, me, heading_x, heading_y, linear_speed)

        if escaping:
            self.last_reason = 'escape_area'
        return linear_speed, angular_speed

    def limit_for_areas(self, me, heading_x, heading_y, linear_speed, areas):
        """
        Summary: Braking-distance barrier in front of the forbidden areas.
        Input: our track, heading vector, linear speed, forbidden areas
        Output: limited linear speed
        Additional info: allowed approach speed sqrt(2 a d), where d is the
                         distance of our edge to the area minus the margin and
                         minus the distance driven during the loop latency.
        """
        for area in areas:
            distance, normal_x, normal_y = area.signed_distance(me.x, me.y)
            distance -= ROBOT_RADIUS + self.margin + self.latency * me.speed
            if distance < AREA_INFLUENCE_DISTANCE:
                towards = -(heading_x * normal_x + heading_y * normal_y)
                max_approach = math.sqrt(2.0 * self.area_deceleration * max(distance, 0.0))
                limited_speed = limit_approach(linear_speed, towards, max_approach)
                if limited_speed != linear_speed:
                    self.last_reason = 'area'
                linear_speed = limited_speed
        return linear_speed

    def limit_for_walls(self, me, heading_x, heading_y, linear_speed):
        """
        Summary: Do not ram the walls.
        Input: our track, heading vector, linear speed
        Output: limited linear speed
        Additional info: allowed approach speed = gain * distance + a small
                         minimum (so we can still push the ball along a wall).
        """
        distance, normal_x, normal_y = self.field.wall_distance(me.x, me.y)
        distance -= ROBOT_RADIUS + WALL_MARGIN
        if distance < WALL_INFLUENCE_DISTANCE:
            towards = -(heading_x * normal_x + heading_y * normal_y)
            max_approach = WALL_APPROACH_GAIN * max(distance, 0.0) + WALL_MIN_APPROACH_SPEED
            linear_speed = limit_approach(linear_speed, towards, max_approach)
        return linear_speed

    def limit_for_robots(self, world, me, heading_x, heading_y, linear_speed):
        """
        Summary: No collision we would be responsible for.
        Input: world, our track, heading vector, linear speed
        Output: limited linear speed
        Additional info: approach speed <= gain * (distance - stop distance);
                         stand still when an enemy comes at us fast, unless we
                         already move away from it.
                         The distance is the one expected after the loop
                         latency: the camera pose is old and the robot reacts
                         late, and in that time an enemy driving at us comes
                         closer (distance - latency * its approach speed).
        """
        enemy_names = set(world.enemy_names)
        for name, other in world.other_robots():
            offset_x = other.x - me.x
            offset_y = other.y - me.y
            distance = math.hypot(offset_x, offset_y)
            if SMALL_NUMBER < distance <= ROBOT_INFLUENCE_DISTANCE:
                direction_x = offset_x / distance
                direction_y = offset_y / distance
                towards = heading_x * direction_x + heading_y * direction_y
                other_approach = max(0.0, -(other.velocity_x * direction_x + other.velocity_y * direction_y))
                expected_distance = distance - self.latency * other_approach
                max_approach = max(0.0, ROBOT_APPROACH_GAIN * (expected_distance - self.stop_distance))
                limited_speed = limit_approach(linear_speed, towards, max_approach)
                if limited_speed != linear_speed:
                    self.last_reason = 'robot'
                linear_speed = limited_speed
                # an enemy is coming at us: stand still
                if self.freeze and name in enemy_names and distance < FREEZE_DISTANCE:
                    enemy_approach = -(other.velocity_x * direction_x + other.velocity_y * direction_y)
                    moving_away = linear_speed * towards <= -MOVING_AWAY_SPEED
                    if enemy_approach > FREEZE_ENEMY_SPEED and not moving_away:
                        linear_speed = 0.0
                        self.last_reason = 'freeze'
        return linear_speed


# ==================================================================== driver
class Driver:
    """
    Summary: Acceleration limits and conversion to wheel speeds.
    Additional info: members the limits and the last speeds (linear_speed,
                     angular_speed). The simulated wheels are very strong; on
                     real robots the limits must be lowered.
    """

    def __init__(self, max_acceleration=MAX_ACCELERATION, max_deceleration=MAX_DECELERATION,
                 max_angular_acceleration=MAX_ANGULAR_ACCELERATION, max_angular_speed=MAX_ANGULAR_SPEED,
                 turn_scale=1.0):
        """
        Summary: Stores the limits.
        Input: max_acceleration, max_deceleration (m/s^2), max_angular_acceleration
               (rad/s^2), max_angular_speed (rad/s), turn_scale (factor on every
               turn command)
        Output: -
        Additional info: turn_scale < 1 makes all turn controllers softer. The
                         real robots need that: their positions arrive late,
                         and a strong turn controller with delay overshoots and
                         spins back and forth.
        """
        self.max_acceleration = max_acceleration
        self.max_deceleration = max_deceleration
        self.max_angular_acceleration = max_angular_acceleration
        self.max_angular_speed = max_angular_speed
        self.turn_scale = turn_scale
        self.linear_speed = 0.0
        self.angular_speed = 0.0

    def reset(self):
        """
        Summary: Forgets the last speeds (after the referee moved the robots).
        Input: -
        Output: -
        Additional info: -
        """
        self.linear_speed = 0.0
        self.angular_speed = 0.0

    def wheel_command(self, linear_speed, angular_speed, period):
        """
        Summary: Applies the acceleration limits and returns the wheel speeds.
        Input: wanted (v, w), control period (s)
        Output: (left wheel, right wheel) in rad/s
        Additional info: speeding up is limited by max_acceleration, slowing
                         down by max_deceleration.
        """
        speed_up = self.max_acceleration * period
        slow_down = self.max_deceleration * period
        if self.linear_speed >= 0.0:
            self.linear_speed = clamp(linear_speed, self.linear_speed - slow_down, self.linear_speed + speed_up)
        else:
            self.linear_speed = clamp(linear_speed, self.linear_speed - speed_up, self.linear_speed + slow_down)
        angular_speed = clamp(self.turn_scale * angular_speed, -self.max_angular_speed, self.max_angular_speed)
        turn_change = self.max_angular_acceleration * period
        self.angular_speed = clamp(angular_speed, self.angular_speed - turn_change,
                                   self.angular_speed + turn_change)
        return wheels_from_speeds(self.linear_speed, self.angular_speed)


class StuckDetector:
    """
    Summary: Backs the robot off when it is stuck.
    Additional info: stuck = we ask for motion but do not move for
                     STUCK_TIME (pushing a wall or a robot). Then the robot
                     drives the other way for BACK_OFF_TIME, turning a little.
                     Members stuck_since, back_off_until, back_off_direction.
    """

    def __init__(self):
        """
        Summary: Not stuck.
        Input: -
        Output: -
        Additional info: -
        """
        self.stuck_since = None
        self.back_off_until = -1.0
        self.back_off_direction = -1.0

    def check(self, world, wanted_linear_speed):
        """
        Summary: Checks for being stuck and gives the back-off command.
        Input: world, the linear speed the role asks for
        Output: (v, w) to back off, or None when not stuck
        Additional info: the back-off command still passes the safety filter.
        """
        me = world.my_track()
        now = world.time
        command = None
        if now < self.back_off_until:
            command = (self.back_off_direction * BACK_OFF_SPEED, BACK_OFF_TURN_SPEED)
        elif abs(wanted_linear_speed) > STUCK_COMMAND_SPEED and me.speed < STUCK_ACTUAL_SPEED:
            if self.stuck_since is None:
                self.stuck_since = now
            elif now - self.stuck_since > STUCK_TIME:
                # back off against the direction we wanted to drive
                self.back_off_direction = -1.0 if wanted_linear_speed > 0.0 else 1.0
                self.back_off_until = now + BACK_OFF_TIME
                self.stuck_since = None
        else:
            self.stuck_since = None
        return command
