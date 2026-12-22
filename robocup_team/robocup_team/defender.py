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
           - If the ball lies still, it does not keep blocking (rule 7) but
             plays the ball like the zone defender.
         The change between blocking and playing the ball is a weight (no hard
         switch), because hard switches overshoot on the real robot.
         TWO DEFENDERS (no goalkeeper): the field is split along its length
         into a left and a right side. The defender of the ball's side plays or
         blocks, the other one covers the goal in front of our penalty area. If
         the ball is past the defender of that side, the other one helps.
         Everything is in the TEAM FRAME: our goal at -x.
"""
import math

from .geom import clamp, unit_vector, wrap_angle
from .lean_attacker import avoid_robots, blend
from .parameters import (BEATEN_DISTANCE, BLOCK_ACROSS_DISTANCE, BLOCK_AWAY_DIRECTION, BLOCK_BALL_SPEED,
                         BLOCK_BLEND, BLOCK_ENEMY_DISTANCE, BLOCK_GOAL_WEIGHT, BLOCK_HOLD_GAP, BLOCK_LINE_X,
                         BLOCK_MIN_GAP, BLOCK_PATIENCE, BLOCK_PLAY_TIME, BLOCK_SIDE_GAIN, BLOCK_SPEED, BLOCK_STEP,
                         BLOCK_STILL_SPEED, BLOCK_TIME_RESERVE, COVER_BLEND, COVER_GAP, COVER_MAX_Y, COVER_OVERLAP,
                         COVER_SEPARATION, COVER_SHOT_SPEED, FIRST_DEFENDER_GAP, HELP_WHEN_BEATEN, LEAN_WAIT_GAP,
                         PARTNER_PATIENCE, PARTNER_TIMEOUT, SIDE_HYSTERESIS, ZONE_DEFENDER_EMPTY_GAP,
                         ZONE_TURN_GAIN)
from .roles import ROLES
from .team_zones import ZoneDefender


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
        self.block_weight = 0.0
        self.still_since = None         # time since when the ball lies still while we block
        self.play_until = -1.0          # until this time we play the ball instead of blocking
        # two defenders (left and right): one plays the ball ("first"), the other covers the goal
        self.first = None               # name of the defender that plays the ball
        self.cover_weight = 0.0         # 0 = first defender, 1 = covering
        self.partner_still_since = None

    # ------------------------------------------------------- two defenders
    def partner(self, world):
        """
        Summary: The other defender, if it is in the game.
        Input: world
        Output: (name, track) or (None, None)
        Additional info: not in the game = never seen, not seen for
                         PARTNER_TIMEOUT, or outside the field (removed by the
                         referee for 30 s). Then we defend alone.
        """
        if world.my_name not in self.team.defender_names:
            return None, None           # wrong names at the start: defend alone, never wait
        for name in self.team.defender_names:
            track = world.robots.get(name)
            if name == world.my_name or track is None or not track.valid:
                continue
            if world.time - track.last_time < PARTNER_TIMEOUT and self.field.inside(track.x, track.y, -0.1):
                return name, track
        return None, None

    def my_side(self, world):
        """
        Summary: Which half of the field is ours, seen from our goal?
        Input: world
        Output: 1.0 = left (y > 0), -1.0 = right (y < 0)
        Additional info: the order of the names in 'defender_robot' decides:
                         first name = left, second name = right. Both robots
                         must be started with the same order.
        """
        return 1.0 if self.team.defender_names[0] == world.my_name else -1.0

    @staticmethod
    def is_beaten(track, ball):
        """
        Summary: Is the ball already past this defender?
        Input: track of the defender, ball
        Output: True or False
        Additional info: past = closer to our goal line than the robot.
        """
        return ball.x < track.x - BEATEN_DISTANCE

    def am_first(self, world):
        """
        Summary: Do we play the ball, or does the other defender?
        Input: world
        Output: True = the ball is on our side, False = we cover
        Additional info: the field is split along its length: left and right
                         defender. In the middle strip of +-SIDE_HYSTERESIS the
                         duty does not change, so near the middle line they do
                         not both go or both wait. No messages are needed, both
                         see the same ball. If the partner is out of the game
                         we play both sides; if it should play but does not
                         move (driver off, no camera data), we take over after
                         PARTNER_PATIENCE.
        """
        name, track = self.partner(world)
        if track is None:
            self.first = world.my_name
            return True
        ball = world.ball
        left, right = self.team.defender_names[:2]
        if ball.y > SIDE_HYSTERESIS or (self.first is None and ball.y >= 0.0):
            self.first = left
        elif ball.y < -SIDE_HYSTERESIS or self.first is None:
            self.first = right
        # the first defender is beaten (ball closer to our goal than it is) and
        # the other one is still in front of the ball: the other one helps
        tracks = {world.my_name: world.my_track(), name: track}
        other = right if self.first == left else left
        if HELP_WHEN_BEATEN and ball.x < 0.0 and self.is_beaten(tracks[self.first], ball) \
                and not self.is_beaten(tracks[other], ball):
            return other == world.my_name
        # partner is first, but stands still away from a ball in our half
        waiting = (self.first == name and track.speed < 0.03 and ball.x < 0.0
                   and math.hypot(track.x - ball.x, track.y - ball.y) > 0.6)
        if not waiting:
            self.partner_still_since = None
        elif self.partner_still_since is None:
            self.partner_still_since = world.time
        if self.partner_still_since is not None and world.time - self.partner_still_since > PARTNER_PATIENCE:
            return True
        return self.first == world.my_name

    def cover_point(self, world):
        """
        Summary: Where the covering defender stands: in front of our area, in the shot line.
        Input: world
        Output: (x, y)
        Additional info: x = area edge + COVER_GAP. y = where the line ball ->
                         goal centre crosses that x; if the ball rolls towards
                         our goal, where the ball itself will cross it. At
                         least COVER_SEPARATION away from the first defender.
        """
        ball = world.ball
        area = self.field.own_penalty_area
        goal_x, goal_y = self.field.own_goal_center
        x = area.x_max + COVER_GAP
        y = goal_y
        if ball.x > x:
            y = goal_y + (ball.y - goal_y) * (x - goal_x) / (ball.x - goal_x)
            if ball.velocity_x < -COVER_SHOT_SPEED:
                y = ball.y + ball.velocity_y * (x - ball.x) / ball.velocity_x
        # from our own side: at most COVER_OVERLAP over the middle
        if self.my_side(world) > 0.0:
            y = clamp(y, -COVER_OVERLAP, COVER_MAX_Y)
        else:
            y = clamp(y, -COVER_MAX_Y, COVER_OVERLAP)
        _, first = self.partner(world)
        if first is not None and abs(first.x - x) < COVER_SEPARATION:
            side = math.sqrt(COVER_SEPARATION ** 2 - (first.x - x) ** 2)
            if abs(y - first.y) < side:
                # leave the ball side to the first defender, stay on the goal side of it
                y = first.y + side if first.y < goal_y else first.y - side
        return x, y

    def cover(self, world):
        """
        Summary: Covering: keep our goal closed while the partner plays the ball.
        Input: world
        Output: (v, w)
        Additional info: far away normal steering around robots; close to the
                         point the robot stands parallel to the goal line and
                         follows the ball forwards / backwards.
        """
        me = world.my_track()
        target = self.cover_point(world)
        if math.hypot(target[0] - me.x, target[1] - me.y) > BLOCK_ACROSS_DISTANCE and self.avoid:
            target = avoid_robots(world, me, target)
        return self.drive_across(me, target, 0.5 * math.pi)

    def home_point(self, ball):
        """
        Summary: Guard point on the line ball -> our goal.
        Input: ball
        Output: (x, y)
        Additional info: if no robot may be in the penalty area, the
                         goalkeeper stands right in front of it. Then we guard
                         further forward (ZONE_DEFENDER_EMPTY_GAP), so that we
                         do not stand in each other's way.
        """
        if not self.parameters.get('empty_areas', False):
            return super().home_point(ball)
        area = self.field.own_penalty_area
        goal_x, goal_y = self.field.own_goal_center
        two_defenders = len(self.team.defender_names) > 1
        x = area.x_max + (FIRST_DEFENDER_GAP if two_defenders else ZONE_DEFENDER_EMPTY_GAP)
        direction_x, direction_y = unit_vector(ball.x - goal_x, ball.y - goal_y)
        y = goal_y + direction_y / direction_x * (x - goal_x) if direction_x > 0.05 else ball.y
        return x, clamp(y, -1.0, 1.0)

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

    def should_block(self, world, enemy):
        """
        Summary: Is an enemy bringing the ball towards our goal?
        Input: world, enemy at the ball (or None)
        Output: True or False
        Additional info: not when the ball is in our penalty area (goalkeeper)
                         or when the enemy pushes it away from our goal.
        """
        ball = world.ball
        if enemy is None or ball.x > BLOCK_LINE_X or self.field.own_penalty_area.contains(ball.x, ball.y):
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
        direction_x, direction_y = self.attack_direction(ball, enemy)
        return self.drive_across(me, target, math.atan2(direction_x, -direction_y))

    def drive_across(self, me, target, across):
        """
        Summary: Drives to a point and stays parallel to a line there.
        Input: our track, target point, across (direction of the line, rad)
        Output: (v, w)
        Additional info: used for blocking and for covering.
        """
        delta_x, delta_y = target[0] - me.x, target[1] - me.y
        if math.hypot(delta_x, delta_y) > BLOCK_ACROSS_DISTANCE:
            return self.steer(me, target, self.block_speed)
        if math.cos(across - me.heading) < 0.0:
            across += math.pi               # the end of the axis that needs less turning
        along_error = delta_x * math.cos(across) + delta_y * math.sin(across)
        side_error = -delta_x * math.sin(across) + delta_y * math.cos(across)
        # lean towards the line while driving (mirrored when driving backwards)
        lean = clamp(2.0 * side_error, -0.6, 0.6) * clamp(along_error / 0.1, -1.0, 1.0)
        alpha = wrap_angle(across + lean - me.heading)
        facing = max(0.0, math.cos(alpha))
        linear = clamp(BLOCK_SIDE_GAIN * along_error, -self.block_speed, self.block_speed) * facing * facing
        return linear, ZONE_TURN_GAIN * alpha

    def play(self, world):
        """
        Summary: First defender: play the ball or block. Second defender: cover the goal.
        Input: world
        Output: (v, w, status)
        Additional info: the change of duty is a weight (COVER_BLEND per step),
                         as everywhere else, so nobody stops or jumps.
        """
        first = self.am_first(world)
        self.cover_weight += COVER_BLEND * ((0.0 if first else 1.0) - self.cover_weight)
        linear, angular, status = self.play_ball(world)
        if self.cover_weight > 0.02:
            cover_linear, cover_angular = self.cover(world)
            weight = 1.0 if self.cover_weight > 0.98 else self.cover_weight
            linear += weight * (cover_linear - linear)
            angular += weight * (cover_angular - angular)
            if weight > 0.5:
                status = {'mode': 'cover'}
        return linear, angular, status

    def play_ball(self, world):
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
