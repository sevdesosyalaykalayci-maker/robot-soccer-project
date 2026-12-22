"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: BASE roles for the teammates on the real robots (no strategy yet):
           K  goalkeeper base: stands on its HOME point in front of our goal
              and faces the ball
           D0 defender base:   stands on its HOME point in front of our
              penalty area and faces the ball (the zone defender D in
              team_zones.py is the first real defender strategy)
         Everything around them already works: motion capture, field frame,
         red/blue side, safety filter (penalty areas, other robots), smooth
         steering, drive commands. The strategy goes into choose_target() -
         look for "STRATEGY".
         Everything is in the TEAM FRAME: our goal at x = -half_length, the
         enemy goal at x = +half_length, whatever side we play on.
"""
import math

from .geom import clamp, wrap_angle
from .parameters import (BASE_ARRIVED_DISTANCE, BASE_DEFENDER_GAP, BASE_KEEPER_AREA_GAP, BASE_KEEPER_GAP, BASE_SPEED,
                         BASE_TURN_GAIN)
from .roles import ROLES, Role


class BaseRole(Role):
    """
    Summary: Drives smoothly to a target point and faces the ball there.
    Additional info: a role only has to say WHERE it wants to stand
                     (choose_target); driving there is the same for all.
    """
    name = 'base'
    uses_team_rule = False

    def __init__(self, field, parameters=None):
        """
        Summary: Stores the speed.
        Input: field, parameters (ROS parameters, may hold 'base_speed')
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.speed = self.parameters.get('base_speed', BASE_SPEED)

    def choose_target(self, world):
        """
        Summary: STRATEGY: where should the robot stand now?
        Input: world (world.my_track(), world.ball, world.teammate_tracks(),
               world.enemy_tracks(), self.field)
        Output: (x, y, mode name)
        Additional info: written by each role.
        """
        raise NotImplementedError

    def play(self, world):
        """
        Summary: Drives to the target, then turns towards the ball.
        Input: world
        Output: (v, w, status)
        Additional info: steering law (same as the lean attacker):
                           w = BASE_TURN_GAIN * alpha
                           v = speed * cos(alpha)^2 * min(1, distance / 0.2)
                         alpha = heading error to the target. At the target
                         (closer than BASE_ARRIVED_DISTANCE) it only turns to
                         the ball.
        """
        me = world.my_track()
        ball = world.ball
        target_x, target_y, mode = self.choose_target(world)
        distance = math.hypot(target_x - me.x, target_y - me.y)
        if distance < BASE_ARRIVED_DISTANCE:
            alpha = wrap_angle(math.atan2(ball.y - me.y, ball.x - me.x) - me.heading)
            return 0.0, BASE_TURN_GAIN * alpha, {'mode': mode + '_ready'}
        alpha = wrap_angle(math.atan2(target_y - me.y, target_x - me.x) - me.heading)
        facing = max(0.0, math.cos(alpha))
        linear = self.speed * facing * facing * min(1.0, distance / 0.2)
        return linear, BASE_TURN_GAIN * alpha, {'mode': mode}


class KeeperBase(BaseRole):
    """
    Summary: Goalkeeper base: HOME point in front of the middle of our goal.
    Additional info: the goalkeeper may be in our own penalty area (rule 5),
                     so only the enemy area is forbidden for it.
    """
    name = 'K'

    def __init__(self, field, parameters=None):
        """
        Summary: Only the enemy penalty area is forbidden.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.forbidden_areas = [field.enemy_penalty_area]

    def choose_target(self, world):
        """
        Summary: STRATEGY (to do): for now the middle of the goal, BASE_KEEPER_GAP in front of it.
        Input: world
        Output: (x, y, mode)
        Additional info: ideas: follow the ball's y (clamped to the goal
                         width), go to the ball when it is close to our goal.
        """
        goal_x, goal_y = self.field.own_goal_center
        if self.parameters.get('empty_areas', False):
            # nobody may be in our area: stand right in front of it
            area = self.field.own_penalty_area
            return area.x_max + BASE_KEEPER_AREA_GAP, area.center_y, 'keeper_home'
        target_y = clamp(goal_y, -self.field.goal_half_width, self.field.goal_half_width)
        return goal_x + BASE_KEEPER_GAP, target_y, 'keeper_home'


class DefenderBase(BaseRole):
    """
    Summary: Defender base: HOME point in front of our penalty area.
    Additional info: field players may not enter either penalty area.
    """
    name = 'D'

    def choose_target(self, world):
        """
        Summary: STRATEGY (to do): for now in front of the middle of our penalty area.
        Input: world
        Output: (x, y, mode)
        Additional info: ideas: stand on the line ball -> our goal, mark the
                         enemy robot closest to our goal.
        """
        area = self.field.own_penalty_area
        return area.x_max + BASE_DEFENDER_GAP, area.center_y, 'defender_home'


ROLES['K0'] = KeeperBase       # the plain base; role K is the goalkeeper of keeper.py
ROLES['D0'] = DefenderBase       # the plain base; role D is the blocking defender (defender.py)
