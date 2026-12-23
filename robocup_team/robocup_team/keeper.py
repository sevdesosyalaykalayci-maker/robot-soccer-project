"""
Date: 22.12.2026
Developed by: Sevde Aykalayci (based on the goalkeeper base of Tim Bendele, base_roles.py)
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: GOALKEEPER (role K) that follows the ball and closes the goal.
           - It moves on a LINE parallel to the goal line. On this line it
             stands where the line ball -> middle of our goal crosses it, so it
             is always between ball and goal.
           - If the ball rolls towards our goal, it goes to the point where
             the ball itself will cross the line.
           - It stands ALONG the line, not facing the ball: a
             differential-drive robot cannot move sideways, but like this it
             follows the ball by driving forwards and backwards, without
             turning first.
           - If the ball was not seen for KEEPER_BALL_TIMEOUT (a robot hides
             its marker), it holds the line where the ball was last seen:
             no clearing and no shot prediction on old data.
           - Where the line is depends on the rules (keeper_in_area):
             in front of our goal if the goalkeeper may be in our penalty
             area, else in front of the area. Inside, it also pushes a slow
             ball out of the area to the side.
         Everything is in the TEAM FRAME: our goal at -x.
"""
import math

from .geom import clamp, wrap_angle
from .lean_attacker import LeanAttacker, avoid_robots
from .parameters import (KEEPER_AREA_GAP, KEEPER_BACK_DISTANCE, KEEPER_BALL_TIMEOUT, KEEPER_CLEAR_AHEAD,
                         KEEPER_CLEAR_SPEED, KEEPER_GOAL_GAP, KEEPER_LINE_DISTANCE, KEEPER_POST_REACH, KEEPER_SHOT_SPEED,
                         KEEPER_SIDE_GAIN, KEEPER_SMOOTHING, KEEPER_SPEED, KEEPER_SWEEP_PAST,
                         KEEPER_TURN_GAIN, ROBOT_RADIUS)
from .roles import ROLES


class Keeper(LeanAttacker):
    """
    Summary: Goalkeeper on a line between the ball and our goal.
    Additional info: uses the ball play of the lean attacker only to clear a
                     slow ball. Members in_area (may we be in our own area?),
                     line_y (smoothed target on the line), clearing,
                     returning (driving back to the line).
    """
    name = 'K'

    def __init__(self, field, parameters=None):
        """
        Summary: Reads the rule and the speed.
        Input: field, parameters ('keeper_in_area', 'empty_areas', 'keeper_speed')
        Output: -
        Additional info: with empty_areas (no robot in any area) and without
                         keeper_in_area the goalkeeper stays outside.
        """
        super().__init__(field, parameters)
        self.in_area = self.parameters.get('keeper_in_area', False) or not self.parameters.get('empty_areas', False)
        self.keeper_speed = self.parameters.get('keeper_speed', KEEPER_SPEED)
        self.forbidden_areas = [field.enemy_penalty_area]
        if not self.in_area:
            self.forbidden_areas = [field.own_penalty_area, field.enemy_penalty_area]
        self.line_y = None
        self.ball_is_old = False
        self.clearing = False
        self.sweep_side = 0.0       # +1 / -1 while pushing a ball along the line, else 0
        self.returning = True

    def line_x(self):
        """
        Summary: Where the goalkeeper's line is.
        Input: -
        Output: x in m
        Additional info: -
        """
        if self.in_area:
            return self.field.own_goal_center[0] + KEEPER_GOAL_GAP
        return self.field.own_penalty_area.x_max + KEEPER_AREA_GAP

    def line_point(self, ball):
        """
        Summary: Where to stand on the line now.
        Input: ball
        Output: (x, y)
        Additional info: y of the line ball -> goal centre at x; for a ball
                         that rolls towards our goal the y where it will cross.
                         Never further to the side than needed to close the
                         goal: the shot lines to the posts end at the posts,
                         so the limit is the half goal width - KEEPER_POST_REACH.
        """
        goal_x, goal_y = self.field.own_goal_center
        x = self.line_x()
        limit = max(0.1, self.field.goal_half_width - KEEPER_POST_REACH)
        if ball.x > x + 0.05:
            y = goal_y + (ball.y - goal_y) * (x - goal_x) / (ball.x - goal_x)
            if ball.velocity_x < -KEEPER_SHOT_SPEED and not self.ball_is_old:
                crossing = ball.y + ball.velocity_y * (x - ball.x) / ball.velocity_x
                at_goal = ball.y + ball.velocity_y * (goal_x - ball.x) / ball.velocity_x
                if abs(at_goal - goal_y) < self.field.goal_half_width + 0.2:
                    y = crossing        # it would go in (or nearly): meet it
                    limit = self.field.goal_half_width
        else:
            y = ball.y                  # ball beside or behind us
        return x, clamp(y, goal_y - limit, goal_y + limit)

    def should_clear(self, world):
        """
        Summary: Push the ball out of our area?
        Input: world
        Output: True or False
        Additional info: only if we may be in the area, the ball is in it,
                         slow, and not closer to the goal line than we are
                         (else we could push it into our own goal).
        """
        ball = world.ball
        area = self.field.own_penalty_area
        if not self.in_area or self.ball_is_old:
            return False        # never drive at a ball we do not see
        margin = 0.1 if self.clearing else 0.0
        me = world.my_track()
        # only a ball clearly in front of us: beside us there is no room to get
        # behind it (real robot, 22.12.: it turned on the spot for 16 s)
        return (area.contains(ball.x, ball.y, margin) and ball.speed < KEEPER_CLEAR_SPEED
                and ball.x > me.x + KEEPER_CLEAR_AHEAD - margin)

    def should_sweep(self, world):
        """
        Summary: Push a slow ball that lies beside us in our area along the line, away from the goal centre?
        Input: world
        Output: True or False (self.sweep_side = direction, +1 / -1)
        Additional info: no turning: the robot keeps driving along its line.
                         Only outwards (never across the goal mouth), only a
                         ball that is not behind our line (a round robot would
                         deflect that one towards the goal). The ball speed
                         only counts at the start: a pushed ball is fast.
        """
        ball = world.ball
        me = world.my_track()
        area = self.field.own_penalty_area
        goal_y = self.field.own_goal_center[1]
        started = self.sweep_side != 0.0
        if started:
            side = self.sweep_side
        elif abs(ball.y - goal_y) > 0.1:
            side = 1.0 if ball.y > goal_y else -1.0
        else:
            side = 1.0 if ball.y > me.y else -1.0
        ahead = (ball.y - me.y) * side
        sweep = (self.in_area and not self.ball_is_old and not self.returning
                 and area.contains(ball.x, ball.y, 0.1 if started else 0.0)
                 and ball.x > me.x - (0.05 if started else 0.0)
                 and ball.velocity_x > -KEEPER_SHOT_SPEED
                 and (ahead > 0.0 if started else ahead > 0.1 and ball.speed < KEEPER_CLEAR_SPEED))
        self.sweep_side = side if sweep else 0.0
        return sweep

    def aim_point(self, world, ball):
        """
        Summary: Clear forwards and to the side where the ball already is.
        Input: world, ball
        Output: (x, y)
        Additional info: never across our own goal.
        """
        side = 1.0 if ball.y > 0.0 else -1.0
        return ball.x + 1.0, ball.y + 0.6 * side

    def play(self, world):
        """
        Summary: Clear a slow ball in our area, else follow the ball on the line.
        Input: world
        Output: (v, w, status)
        Additional info: far from the line normal steering (around robots);
                         close to it the robot stands parallel to the goal line
                         and drives forwards / backwards.
        """
        me = world.my_track()
        ball = world.ball
        self.ball_is_old = ball.last_time is None or world.time - ball.last_time > KEEPER_BALL_TIMEOUT
        self.clearing = self.should_clear(world)
        if self.clearing:
            linear, angular, _ = super().play(world)
            return linear, angular, {'mode': 'keeper_clear'}

        x, y = self.line_point(ball)
        sweeping = self.should_sweep(world)
        if sweeping:
            goal_y, reach = self.field.own_goal_center[1], self.field.goal_half_width
            y = clamp(ball.y + self.sweep_side * KEEPER_SWEEP_PAST, goal_y - reach, goal_y + reach)
        self.line_y = y if self.line_y is None else self.line_y + KEEPER_SMOOTHING * (y - self.line_y)
        target = (x, self.line_y)
        delta_x, delta_y = target[0] - me.x, target[1] - me.y
        # too far from the line: drive back until really on it (two limits, so it does not switch
        # back and forth); a ball rolling at our goal is more important than the perfect line
        shot = (ball.velocity_x < -KEEPER_SHOT_SPEED and not self.ball_is_old
                and abs(delta_x) < KEEPER_LINE_DISTANCE)
        if abs(delta_x) > KEEPER_LINE_DISTANCE or abs(delta_y) > 3.0 * KEEPER_LINE_DISTANCE:
            self.returning = True
        elif shot or math.hypot(delta_x, delta_y) < KEEPER_BACK_DISTANCE:
            self.returning = False
        if self.returning:
            if self.avoid:
                target = avoid_robots(world, me, target)
            linear, angular = self.steer(me, target, self.keeper_speed)
            return linear, angular, {'mode': 'keeper_return'}

        # heading +-90 deg, whichever is closer; lean a little towards the line while driving
        along = 1.0 if math.sin(me.heading) >= 0.0 else -1.0
        speed = clamp(KEEPER_SIDE_GAIN * delta_y, -self.keeper_speed, self.keeper_speed)
        lean = clamp(2.0 * delta_x, -0.5, 0.5) * clamp(delta_y / 0.1, -1.0, 1.0)
        heading = along * 0.5 * math.pi - lean
        alpha = wrap_angle(heading - me.heading)
        facing = max(0.0, math.cos(alpha))
        mode = 'keeper_no_ball' if self.ball_is_old else 'keeper_sweep' if sweeping else 'keeper_line'
        return along * speed * facing * facing, KEEPER_TURN_GAIN * alpha, {'mode': mode}


ROLES['K'] = Keeper
