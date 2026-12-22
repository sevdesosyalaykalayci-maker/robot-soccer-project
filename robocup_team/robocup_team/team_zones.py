"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: ZONE TEAMWORK of attacker and defender (no messages: both robots see
         the same camera data and decide the same way).
           - Who plays the ball (the OWNER): the defender in our half, the
             attacker in the enemy half. In the middle (ZONE_LOW .. ZONE_HIGH)
             the owner keeps the ball (hysteresis), so they do not switch
             back and forth.
           - The other one SUPPORTS:
               attacker: beside the ball, a little ahead of it, so the ball
                         pushed forward by the defender comes to it
               defender: in front of our penalty area, on the line ball ->
                         our goal
           - FLUENT handover: the switch between "play the ball" and
             "support" is a weight that changes over ~0.5 s (ZONE_BLEND), and
             the steering target moves smoothly between the two targets. The
             robot never stops just because the ball crossed a zone line.
         Roles: Z = zone attacker, D = zone defender (base_roles.py).
         The handover defender -> attacker waits until the attacker is level
         with the ball (it escorts the ball beside it), so it can slide
         behind the ball without pushing it back.
         The partner's motion capture name comes from the ROS parameters
         attacker_robot / defender_robot. If the partner is not seen, the
         robot plays the ball everywhere.
"""
import math

from .geom import clamp, unit_vector, wrap_angle
from .lean_attacker import LeanAttacker, avoid_robots, blend
from .parameters import (SHOOTER_PUSH_BOOST, SHOOTER_SHOT_ANGLE, SHOOTER_SHOT_ZONE,
                         ZONE_ARRIVED_DISTANCE, ZONE_BLEND, ZONE_DEFENDER_GAP, ZONE_FORCE_HANDOVER, ZONE_HIGH,
                         ZONE_LOW, ZONE_READY_AHEAD, ZONE_STEP_BACK, ZONE_STEP_SIDE, ZONE_SUPPORT_AHEAD,
                         ZONE_SUPPORT_SIDE, ZONE_TURN_GAIN)
from .roles import ROLES


class ZoneTeam:
    """
    Summary: The shared zone decision (who owns the ball).
    Additional info: members owner ('attacker' or 'defender'), attacker_name,
                     defender_names (one or two robots).
    """

    def __init__(self, parameters):
        """
        Summary: Reads the partner names.
        Input: parameters (dict with 'attacker_robot', 'defender_robot', may be empty)
        Output: -
        Additional info: -
        """
        self.attacker_name = parameters.get('attacker_robot', '')
        # one or two defenders, comma separated (robot2 or robot2,robot3)
        names = parameters.get('defender_robot', '').split(',')
        self.defender_names = [name.strip() for name in names if name.strip()]
        self.owner = None

    def track(self, world, name):
        """
        Summary: The track of a robot of our team, if it is seen.
        Input: world, name
        Output: track or None
        Additional info: -
        """
        track = world.robots.get(name)
        if track is None or not track.valid:
            return None
        return track

    def update(self, world, my_role):
        """
        Summary: Decides who owns the ball now.
        Input: world, my_role ('attacker' or 'defender')
        Output: 'attacker' or 'defender'
        Additional info: a missing partner: we own the ball. Otherwise the
                         zones with hysteresis (see the file header).
        """
        partner = 'defender' if my_role == 'attacker' else 'attacker'
        partner_names = self.defender_names if partner == 'defender' else [self.attacker_name]
        if all(self.track(world, name) is None for name in partner_names):
            self.owner = my_role
            return self.owner
        ball_x = world.ball.x
        if self.owner is None:
            self.owner = 'attacker' if ball_x > 0.0 else 'defender'
        elif self.owner == 'defender' and ball_x > ZONE_HIGH:
            # hand over only when the attacker can take the ball from behind
            # (not in front of it), or when the ball is far in the enemy half
            attacker = self.track(world, self.attacker_name)
            if attacker.x < ball_x + ZONE_READY_AHEAD or ball_x > ZONE_HIGH + ZONE_FORCE_HANDOVER:
                self.owner = 'attacker'
        elif self.owner == 'attacker' and ball_x < ZONE_LOW:
            self.owner = 'defender'
        return self.owner


class ZonePlayer(LeanAttacker):
    """
    Summary: Plays the ball like the lean attacker when it owns it, otherwise
             goes to its support point; blends smoothly between the two.
    Additional info: members team (ZoneTeam), my_role, weight (0 = support,
                     1 = play the ball), support_carrot (smoothed).
    """
    my_role = 'attacker'

    def __init__(self, field, parameters=None):
        """
        Summary: Starts in support.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.team = ZoneTeam(self.parameters)
        self.weight = 0.0

    def support_point(self, world, ball):
        """
        Summary: Where to stand while the partner plays the ball (written by each role).
        Input: world, ball
        Output: (x, y)
        Additional info: -
        """
        raise NotImplementedError

    def play(self, world):
        """
        Summary: Owner -> play the ball, else support; fluent in between.
        Input: world
        Output: (v, w, status)
        Additional info: weight moves towards 1 (owner) or 0 (support) by
                         ZONE_BLEND per step. The steering target is the
                         blend support point -> ball-play carrot. Special
                         commands of the ball play (waiting at a penalty area)
                         are used only while we clearly own the ball.
        """
        me = world.my_track()
        ball = world.ball
        owner = self.team.update(world, self.my_role)
        wanted = 1.0 if owner == self.my_role else 0.0
        self.weight += ZONE_BLEND * (wanted - self.weight)

        command, carrot, max_speed, mode = self.ball_play(world)
        support_x, support_y = self.support_point(world, ball)
        support_x, support_y = self.field.clamp_inside(support_x, support_y, 0.25)

        if command is not None:
            if self.weight > 0.5:
                return command
            carrot, max_speed, mode = (support_x, support_y), self.speed, 'wait'
        if self.weight < 0.02 and math.hypot(support_x - me.x, support_y - me.y) < ZONE_ARRIVED_DISTANCE:
            # in place: only face the ball
            alpha = wrap_angle(math.atan2(ball.y - me.y, ball.x - me.x) - me.heading)
            return 0.0, ZONE_TURN_GAIN * alpha, {'mode': 'support_ready'}
        target = blend((support_x, support_y), carrot, self.weight)
        if self.avoid:
            target = avoid_robots(world, me, target)
        speed = self.speed + self.weight * (max_speed - self.speed)
        linear, angular = self.steer(me, target, speed)
        return linear, angular, {'mode': mode if self.weight > 0.5 else 'support'}


class ZoneAttacker(ZonePlayer):
    """
    Summary: Zone attacker (role Z): plays the ball in the enemy half.
    Additional info: support point: beside the ball (escort), level with it
                     or slightly behind, on the side towards the field middle.
    """
    name = 'Z'
    my_role = 'attacker'

    def support_point(self, world, ball):
        """
        Summary: Beside the ball, ZONE_SUPPORT_AHEAD along x (negative = slightly behind).
        Input: world, ball
        Output: (x, y)
        Additional info: the side is towards the field middle (y = 0), so
                         the attacker is not squeezed against a wall; it
                         stays out of the enemy penalty area and at most at
                         the middle line + 0.5 m when the ball is deep in our half.
        """
        side = -1.0 if ball.y > 0.0 else 1.0
        x = max(ball.x + ZONE_SUPPORT_AHEAD, ZONE_LOW)
        x = min(x, self.field.enemy_penalty_area.x_min - 0.4)
        return x, ball.y + side * ZONE_SUPPORT_SIDE


class ZoneShooter(ZoneAttacker):
    """
    Summary: Zone attacker with a real shot (role Z2). Everything else is Z.
    Additional info: Z hardly ever reaches its shot speed: with the ball
                     touching the robot the weight "pushing" only reaches
                     about 0.6, and the speed-up starts late and fades out
                     with a small heading error. The robot has to brake well
                     before the area, so the ball stops inside it. Z2 pushes
                     with full weight and speeds up earlier.
    """
    name = 'Z2'

    def __init__(self, field, parameters=None):
        """
        Summary: Sets the shot values.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.push_boost = SHOOTER_PUSH_BOOST
        self.shot_zone = SHOOTER_SHOT_ZONE
        self.shot_angle = SHOOTER_SHOT_ANGLE


class ZoneDefender(ZonePlayer):
    """
    Summary: Zone defender (role D): plays the ball in our half and pushes it
             towards the attacker; otherwise guards in front of our area.
    Additional info: never in either penalty area (ours is the goalkeeper's).
    """
    name = 'D'
    my_role = 'defender'

    def __init__(self, field, parameters=None):
        """
        Summary: Defender speed from the parameters ('base_speed').
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.speed = self.parameters.get('base_speed', self.speed)

    def aim_point(self, world, ball):
        """
        Summary: Where the defender pushes the ball: to the attacker if it is ahead, else to the enemy goal.
        Input: world, ball
        Output: (x, y)
        Additional info: "ahead" = at least 0.3 m further towards the enemy
                         goal than the ball. Aiming a little beyond the
                         attacker, so the ball rolls past its side.
        """
        attacker = self.team.track(world, self.team.attacker_name)
        if attacker is not None and attacker.x > ball.x + 0.3:
            return attacker.x + 0.3, attacker.y
        return self.field.enemy_goal_center

    def support_point(self, world, ball):
        """
        Summary: Guard point; right after a handover first step aside.
        Input: world, ball
        Output: (x, y)
        Additional info: right after handing the ball to the attacker the
                         defender is still behind the ball, exactly where the
                         attacker wants to go. So while the ball is near the
                         middle it backs off diagonally, to the side AWAY from
                         the attacker (ZONE_STEP_BACK behind the ball,
                         ZONE_STEP_SIDE to the side). The further the ball is
                         in the enemy half, the more this blends into the
                         guard point (home_point).
        """
        home_x, home_y = self.home_point(ball)
        attacker = self.team.track(world, self.team.attacker_name)
        if attacker is None:
            return home_x, home_y
        away = -1.0 if attacker.y > ball.y else 1.0
        step_x = ball.x - ZONE_STEP_BACK
        step_y = ball.y + away * ZONE_STEP_SIDE
        far = clamp((ball.x - ZONE_HIGH - 0.4) / 0.8, 0.0, 1.0)
        if ball.x < ZONE_LOW:
            far = 1.0
        return blend((step_x, step_y), (home_x, home_y), far)

    def home_point(self, ball):
        """
        Summary: In front of our penalty area on the line ball -> our goal.
        Input: ball
        Output: (x, y)
        Additional info: x = area edge + ZONE_DEFENDER_GAP; y where the line
                         ball -> goal centre crosses that x, kept within the
                         area width.
        """
        area = self.field.own_penalty_area
        goal_x, goal_y = self.field.own_goal_center
        x = area.x_max + ZONE_DEFENDER_GAP
        direction_x, direction_y = unit_vector(ball.x - goal_x, ball.y - goal_y)
        if direction_x > 0.05:
            y = goal_y + direction_y / direction_x * (x - goal_x)
        else:
            y = ball.y
        return x, clamp(y, area.y_min, area.y_max)


ROLES['Z'] = ZoneAttacker
ROLES['Z2'] = ZoneShooter
ROLES['D1'] = ZoneDefender     # role D is the blocking defender (defender.py), built on this one
