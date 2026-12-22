"""
Date: 22.12.2026
Developed by: Sevde Aykalayci (based on the zone defender of Tim Bendele, team_zones.py)
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: BLOCKING DEFENDER (role D). It keeps the zone teamwork with the
         attacker (role Z) unchanged: same owner rule, same handover. New is
         what it does while an ENEMY brings the ball towards our goal:
           - The zone defender D1 drives around the ball to get behind it. An
             enemy that keeps pushing is faster than this detour, so D1 ends
             up beside or behind the enemy and the ball rolls into our area.
           - This defender does not chase the ball. It predicts the line on
             which the ball is being pushed and drives to the first point of
             that line it can reach BEFORE the ball (block_point).
           - There it stands ACROSS the line, so it can follow the ball to
             both sides by driving forwards or backwards. Facing the ball it
             would have to turn 90 deg first, and the ball gets past.
           - Near the block point it still drives back with the ball: heading
             to the point, forwards or backwards, whichever is quicker.
           - While the attacker plays the ball and an enemy is near it, the
             defender stays on the line ball -> our goal (home_point).
           - In midfield it only blocks a ball that comes towards us.
           - If the ball lies still, it does not keep blocking (rule 7) but
             plays the ball like the zone defender.
         The change between blocking and playing the ball is a weight (no hard
         switch), because hard switches overshoot on the real robot.
         Everything is in the TEAM FRAME: our goal at -x.
"""
import math

from .geom import clamp, unit_vector, wrap_angle
from .lean_attacker import avoid_robots, blend
from .parameters import (BLOCK_ACROSS_DISTANCE, BLOCK_ADVANCE_SPEED, BLOCK_ADVANCE_TIME, BLOCK_ALIGN_DISTANCE,
                         BLOCK_AWAY_DIRECTION, BLOCK_BALL_SPEED, BLOCK_BLEND, BLOCK_ENEMY_DISTANCE,
                         BLOCK_GOAL_WEIGHT, BLOCK_HOLD_GAP, BLOCK_LINE_X, BLOCK_MIN_GAP, BLOCK_PATIENCE,
                         BLOCK_PLAY_TIME, BLOCK_SIDE_GAIN, BLOCK_SPEED, BLOCK_STEP, BLOCK_STILL_SPEED,
                         BLOCK_TIME_RESERVE, GUARD_ENEMY_DISTANCE, GUARD_GAP, LEAN_WAIT_GAP, TEAMMATE_TIMEOUT,
                         ZONE_HIGH, ZONE_LOW, ZONE_TURN_GAIN)
from .roles import ROLES
from .team_zones import ZoneDefender, ZoneTeam


class DefenderTeam(ZoneTeam):
    """
    Summary: The zone decision (who owns the ball), seen by the defender.
    Additional info: same rule as ZoneTeam while the attacker is on the field.
                     Different when it is not: the defender does not run after
                     the ball into the enemy half, somebody has to stay back.
    """

    def __init__(self, parameters, field):
        """
        Summary: Like ZoneTeam, and keeps the field.
        Input: parameters, field
        Output: -
        Additional info: -
        """
        super().__init__(parameters)
        self.field = field

    def track(self, world, name):
        """
        Summary: Track of a teammate that is really in the game.
        Input: world, name
        Output: track or None
        Additional info: not in the game = outside the field (removed for
                         30 s) or not seen for TEAMMATE_TIMEOUT.
        """
        track = super().track(world, name)
        if track is None or world.time - track.last_time > TEAMMATE_TIMEOUT:
            return None
        if not self.field.inside(track.x, track.y, -0.1):
            return None
        return track

    def update(self, world, my_role):
        """
        Summary: Decides who owns the ball now.
        Input: world, my_role
        Output: 'attacker' or 'defender'
        Additional info: without the attacker the defender plays the ball only
                         in our half (same limits as with the attacker).
        """
        if self.track(world, self.attacker_name) is not None:
            return super().update(world, my_role)
        if world.ball.x > ZONE_HIGH:
            self.owner = 'attacker'
        elif world.ball.x < ZONE_LOW or self.owner is None:
            self.owner = 'defender'
        return self.owner


class BlockingDefender(ZoneDefender):
    """
    Summary: Zone defender that gets in front of an enemy attack instead of chasing the ball.
    Additional info: members block_weight (0 = zone defender, 1 = block),
                     block_speed (m/s), still_since, play_until (s).
    """
    name = 'D'

    def __init__(self, field, parameters=None):
        """
        Summary: Starts without blocking.
        Input: field, parameters (may hold 'block_speed')
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.block_speed = self.parameters.get('block_speed', BLOCK_SPEED)
        self.team = DefenderTeam(self.parameters, field)
        self.block_weight = 0.0
        self.still_since = None         # time since when the ball lies still while we block
        self.advance_until = -1.0       # until this time the ball counts as coming towards us
        self.play_until = -1.0          # until this time we play the ball instead of blocking

    def home_point(self, ball):
        """
        Summary: Guard point on the line ball -> our goal.
        Input: ball
        Output: (x, y)
        Additional info: if no robot may be in the penalty area, the
                         goalkeeper stands right in front of it. Then we guard
                         further forward (GUARD_GAP), so that we
                         do not stand in each other's way.
        """
        if not self.parameters.get('empty_areas', False):
            return super().home_point(ball)
        area = self.field.own_penalty_area
        goal_x, goal_y = self.field.own_goal_center
        x = area.x_max + GUARD_GAP
        direction_x, direction_y = unit_vector(ball.x - goal_x, ball.y - goal_y)
        y = goal_y + direction_y / direction_x * (x - goal_x) if direction_x > 0.05 else ball.y
        return x, clamp(y, -1.0, 1.0)

    def support_point(self, world, ball):
        """
        Summary: Where to stand while the attacker plays the ball.
        Input: world, ball
        Output: (x, y)
        Additional info: the zone defender D1 steps aside after a handover to
                         make room for the attacker. With an enemy near the
                         ball this opened the way to our goal: the defender
                         stood 1-2 m beside the ball line and came too late.
                         So it only steps aside while no enemy is near.
        """
        for enemy in world.enemy_tracks():
            if math.hypot(enemy.x - ball.x, enemy.y - ball.y) < GUARD_ENEMY_DISTANCE:
                return self.home_point(ball)
        return super().support_point(world, ball)

    def enemy_at_ball(self, world):
        """
        Summary: The enemy robot that has the ball.
        Input: world
        Output: its track, or None
        Additional info: the closest enemy within BLOCK_ENEMY_DISTANCE of the ball.
        """
        ball = world.ball
        closest = None
        closest_distance = BLOCK_ENEMY_DISTANCE
        for enemy in world.enemy_tracks():
            distance = math.hypot(enemy.x - ball.x, enemy.y - ball.y)
            if distance < closest_distance:
                closest = enemy
                closest_distance = distance
        return closest

    def attack_direction(self, ball, enemy):
        """
        Summary: Direction in which the enemy brings the ball.
        Input: ball, enemy
        Output: unit vector (x, y)
        Additional info: a pushed ball rolls along the line robot centre ->
                         ball. The enemy wants to go to our goal, so this
                         line is mixed with the line ball -> our goal.
        """
        goal_x, goal_y = self.field.own_goal_center
        to_goal = unit_vector(goal_x - ball.x, goal_y - ball.y)
        pushed = unit_vector(ball.x - enemy.x, ball.y - enemy.y)
        mixed = blend(pushed, to_goal, BLOCK_GOAL_WEIGHT)
        return unit_vector(mixed[0], mixed[1])

    def block_point(self, me, ball, enemy):
        """
        Summary: First point on the predicted ball line that we reach before the ball.
        Input: our track, ball, enemy
        Output: (x, y)
        Additional info: goes along the line in steps of BLOCK_STEP. Time of
                         the ball = distance / its speed (at least
                         BLOCK_BALL_SPEED), our time = distance / block_speed
                         + BLOCK_TIME_RESERVE. If no point is early enough,
                         the last one in front of our penalty area is taken.
        """
        direction_x, direction_y = self.attack_direction(ball, enemy)
        area = self.field.own_penalty_area
        # already in front of the ball: only move sideways onto the line
        ahead = (me.x - ball.x) * direction_x + (me.y - ball.y) * direction_y
        if ahead > BLOCK_HOLD_GAP:
            x = ball.x + ahead * direction_x
            y = ball.y + ahead * direction_y
            if (area.signed_distance(x, y)[0] > LEAN_WAIT_GAP + 0.1 and self.field.inside(x, y, LEAN_WAIT_GAP)
                    and math.hypot(x - me.x, y - me.y) / self.block_speed < ahead / BLOCK_BALL_SPEED):
                return x, y
        ball_speed = max(BLOCK_BALL_SPEED, ball.speed)
        gap = BLOCK_MIN_GAP
        point = None
        while gap < 3.0:
            x = ball.x + gap * direction_x
            y = ball.y + gap * direction_y
            if area.signed_distance(x, y)[0] < LEAN_WAIT_GAP + 0.1 or not self.field.inside(x, y, LEAN_WAIT_GAP):
                break
            point = (x, y)
            our_time = math.hypot(x - me.x, y - me.y) / self.block_speed + BLOCK_TIME_RESERVE
            if our_time < gap / ball_speed:
                break
            gap += BLOCK_STEP
        if point is None:
            point = self.home_point(ball)
        return point

    def attacker_has_it(self, world):
        """
        Summary: Is our attacker at the ball, on the goal side of it?
        Input: world
        Output: True or False
        Additional info: then it is between the enemy and our goal and plays
                         the ball; we stay at the guard point behind it.
        """
        attacker = self.team.track(world, self.team.attacker_name)
        ball = world.ball
        return (attacker is not None and attacker.x < ball.x
                and math.hypot(attacker.x - ball.x, attacker.y - ball.y) < BLOCK_ENEMY_DISTANCE)

    def should_block(self, world, enemy):
        """
        Summary: Is an enemy bringing the ball towards our goal?
        Input: world, enemy at the ball (or None)
        Output: True or False
        Additional info: not when the ball is in our penalty area (goalkeeper)
                         or when the enemy pushes it away from our goal. In
                         midfield only while the ball comes towards us and our
                         attacker does not have it.
        """
        ball = world.ball
        if enemy is None or ball.x > BLOCK_LINE_X or self.field.own_penalty_area.contains(ball.x, ball.y):
            return False
        if ball.velocity_x < -BLOCK_ADVANCE_SPEED:
            self.advance_until = world.time + BLOCK_ADVANCE_TIME
        if ball.x > ZONE_LOW:
            # midfield: only against a ball that really comes towards us. In a
            # duel at a still ball, and when our attacker plays it, blocking
            # would only give up ground.
            if world.time > self.advance_until or self.attacker_has_it(world):
                return False
        # only the line enemy -> ball counts here: attack_direction() always leans towards our goal
        return unit_vector(ball.x - enemy.x, ball.y - enemy.y)[0] < BLOCK_AWAY_DIRECTION

    def waited_too_long(self, world, blocking):
        """
        Summary: Ends a standoff: ball lies still while we only block.
        Input: world, blocking (would we block now?)
        Output: True while we should play the ball instead
        Additional info: rule 7: we may block a shot, but not keep others from
                         the ball by just standing there. After
                         BLOCK_PATIENCE s with a still ball we play it for
                         BLOCK_PLAY_TIME s.
        """
        now = world.time
        if now < self.play_until:
            return True
        if not blocking or world.ball.speed > BLOCK_STILL_SPEED:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        elif now - self.still_since > BLOCK_PATIENCE:
            self.still_since = None
            self.play_until = now + BLOCK_PLAY_TIME
        return now < self.play_until

    def block_command(self, me, ball, enemy, target):
        """
        Summary: Drives to the block point and stands ACROSS the attack line.
        Input: our track, ball, enemy, target point
        Output: (v, w)
        Additional info: a differential-drive robot cannot move sideways. If
                         it faces the ball it has to turn 90 deg before it can
                         follow a ball that is pushed past it. So here it
                         stands across the line and follows the ball by
                         driving forwards or BACKWARDS (like a goalkeeper on
                         his line). Far away it uses the normal steering.
        """
        delta_x, delta_y = target[0] - me.x, target[1] - me.y
        distance = math.hypot(delta_x, delta_y)
        if distance > BLOCK_ACROSS_DISTANCE:
            return self.steer(me, target, self.block_speed)
        direction_x, direction_y = self.attack_direction(ball, enemy)
        across = math.atan2(direction_x, -direction_y)
        # heading to the point, forwards or backwards; near the point more and
        # more the direction across the line
        to_point = math.atan2(delta_y, delta_x)
        if math.cos(to_point - me.heading) < 0.0:
            to_point += math.pi
        if math.cos(across - me.heading) < 0.0:
            across += math.pi
        near = clamp((BLOCK_ALIGN_DISTANCE - distance) / (0.5 * BLOCK_ALIGN_DISTANCE), 0.0, 1.0)
        alpha = wrap_angle(to_point - me.heading)
        alpha += near * wrap_angle(across - me.heading - alpha)
        along = delta_x * math.cos(me.heading) + delta_y * math.sin(me.heading)
        facing = max(0.0, math.cos(alpha))
        linear = clamp(BLOCK_SIDE_GAIN * along, -self.block_speed, self.block_speed) * facing
        return linear, ZONE_TURN_GAIN * alpha

    def play(self, world):
        """
        Summary: Block an enemy attack, otherwise play like the zone defender.
        Input: world
        Output: (v, w, status)
        Additional info: v and w of the two behaviours are mixed with
                         block_weight, which changes by BLOCK_BLEND per step.
        """
        zone_linear, zone_angular, status = super().play(world)
        enemy = self.enemy_at_ball(world)
        blocking = self.should_block(world, enemy)
        if self.waited_too_long(world, blocking):
            blocking = False
        self.block_weight += BLOCK_BLEND * ((1.0 if blocking else 0.0) - self.block_weight)
        if enemy is None or self.block_weight < 0.02:
            return zone_linear, zone_angular, status

        me = world.my_track()
        ball = world.ball
        target = self.block_point(me, ball, enemy)
        if self.avoid and math.hypot(target[0] - me.x, target[1] - me.y) > BLOCK_ACROSS_DISTANCE:
            target = avoid_robots(world, me, target)
        linear, angular = self.block_command(me, ball, enemy, target)
        weight = clamp(self.block_weight, 0.0, 1.0)
        linear = zone_linear + weight * (linear - zone_linear)
        angular = zone_angular + weight * (angular - zone_angular)
        if weight > 0.5:
            status = {'mode': 'block'}
        return linear, angular, status


ROLES['D'] = BlockingDefender
