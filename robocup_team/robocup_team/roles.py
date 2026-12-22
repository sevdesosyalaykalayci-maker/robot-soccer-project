"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: The strategy: the three roles of the team and the team rule.
         Everything is in the TEAM FRAME (our goal at x = -3, the enemy goal at
         x = +3). The field is split into thirds at x = -1 and x = +1.
           A Attacker   gets behind the ball on the line ball -> target and
                        pushes; runs back when the enemy attacks; protects a
                        lead in the last minute
           B Goalkeeper HOME in front of our goal (following the ball sideways),
                        CHARGE at the ball in our third (clearing to the side),
                        BLOCK the shot line when an enemy has the ball close to
                        our goal
           C Defender   stands on the shot line of the enemy attacker, in front
                        of our penalty area, not right behind our own attacker
           Team rule    if all three of us are within 1 m, the one furthest
                        from the ball (not the attacker) makes room
         Every role returns (v, w, status): forward speed in m/s, turning speed
         in rad/s, and a dict whose 'mode' tells what the robot is doing. The
         safety filter (motion.py) checks every command afterwards.
"""
import math

from .geom import clamp, cross_product, distance_point_to_segment, dot_product, unit_vector, wrap_angle
from .motion import goto, turn_to
from .nav import plan_waypoint
from .parameters import (AIM_AT_KEEPER_SIDE, AIM_SIDE_HYSTERESIS, AIM_SIDE_Y, BACK_OFF_DISTANCE,
                         BACK_OFF_DURATION, BACK_OFF_SLOW_RADIUS, BACK_OFF_TOLERANCE, DRIBBLE_SPEED,
                         KEEPER_SEARCH_DISTANCE, SIDE_PUSH_ANGLE, SIDE_PUSH_DURATION,
                         SIDE_PUSH_MIN_FORWARD, STANDOFF_BALL_DISTANCE, STANDOFF_MAX_MOVE, STANDOFF_MAX_TURN,
                         STANDOFF_TIME, AROUND_BACK_OFFSET, AROUND_BALL_CLEARANCE, AROUND_SIDE_OFFSET,
                         AROUND_WALL_MARGIN, ALIGN_SLOW_RADIUS, ALIGN_TOLERANCE,
                         ATTACKER_LINE_GAP, BALL_IN_AREA_MARGIN, BALL_LOOKAHEAD_TIME,
                         BALL_BEHIND_LINE_MARGIN, BALL_ON_PATH_MARGIN, BEHIND_BALL_DISTANCE,
                         BESIDE_BALL_DISTANCE, BLOCK_BALL_MARGIN, CHARGE_HYSTERESIS,
                         CHARGE_SLOW_RADIUS, CLEAR_AIM_OFFSET, CLEAR_ANGLE, CROWD_DISTANCE,
                         CROWD_RULE_REST_TIME, DEEP_FRACTION, DEFENDER_LINE_GAP, DEFENDER_MAX_Y,
                         DEFENDER_SLOW_RADIUS, DEFENDER_TOLERANCE, DEFENDER_WALL_MARGIN,
                         ENEMY_HAS_BALL_DISTANCE, FIELD_THIRD_X, KEEPER_BLOCK_GAP,
                         KEEPER_HOME_MAX_Y, KEEPER_HOME_OFFSET, KEEPER_POST_OVERLAP,
                         KEEPER_SLOW_RADIUS, KEEPER_TOLERANCE, LATE_GAME_TIME, MAKE_ROOM_DISTANCE,
                         MAKE_ROOM_SLOW_RADIUS, MAKE_ROOM_TIME, MAKE_ROOM_WALL_MARGIN, MATCH_LENGTH, MAX_ANGULAR_SPEED,
                         MAX_LINEAR_SPEED, MIN_LINE_SLOPE, MIN_TOWARDS_GOAL, NO_TOLERANCE,
                         OWN_GOAL_DIRECTION_LIMIT, OWN_GOAL_MARGIN, PASS_THROUGH_SLOW_RADIUS,
                         PREDICTION_WALL_MARGIN, PROTECT_MAX_Y, PROTECT_X, PUSH_AIM_AHEAD,
                         PUSH_SPEED_EXPONENT, PUSH_START_BEHIND, PUSH_START_DISTANCE,
                         PUSH_START_HEADING, PUSH_START_SIDE, PUSH_STOP_BEHIND,
                         PUSH_STOP_DISTANCE, PUSH_STOP_SIDE, PUSH_TURN_GAIN, RETREAT_BEHIND_BALL,
                         RETREAT_BESIDE_BALL, RETREAT_DONE_MARGIN, RETREAT_MAX_Y,
                         RETREAT_MIDDLE_X, RETREAT_MIN_X, RETREAT_SLOW_RADIUS,
                         RETREAT_START_MARGIN, RETREAT_START_SPEED, RETREAT_STOP_SPEED,
                         RETREAT_WALL_MARGIN, ROBOT_BALL_CONTACT_DISTANCE, ROBOT_RADIUS,
                         SHOOT_ZONE_HALF_WIDTH, SHOOT_ZONE_MIN_X, SHOOTING_SPOT, STEP_UP_BEHIND_BALL,
                         STEP_UP_MAX_X, WAIT_AREA_GAP, WAIT_BEHIND_BALL, WAIT_TOLERANCE,
                         WRONG_SIDE_LIMIT)

TEAM_SIZE = 3


def drive_to(world, areas, target_x, target_y, **goto_options):
    """
    Summary: goto(), but around the forbidden penalty areas.
    Input: world, forbidden areas, target point, options passed to goto()
    Output: (v, w)
    Additional info: if the straight line crosses an area, the robot first
                     drives through the nearest free corner of that area
                     (nav.plan_waypoint), without slowing down there.
    """
    me = world.my_track()
    waypoint_x, waypoint_y = plan_waypoint(world.field, areas, me.x, me.y, target_x, target_y)
    if (waypoint_x, waypoint_y) != (target_x, target_y):
        goto_options = dict(goto_options, slow_radius=PASS_THROUGH_SLOW_RADIUS, tolerance=NO_TOLERANCE)
    return goto(me, waypoint_x, waypoint_y, **goto_options)


class Point:
    """
    Summary: A point with x and y (used for the predicted ball position).
    Additional info: members x, y.
    """

    def __init__(self, x, y):
        """
        Summary: Stores the point.
        Input: x, y
        Output: -
        Additional info: -
        """
        self.x = x
        self.y = y


# ================================================================= base role
class Role:
    """
    Summary: What all roles share: the forbidden areas and the team rule.
    Additional info: members field, parameters (ROS parameters, see
                     player_node.py), forbidden_areas, make_room_until,
                     rule_rest_until, make_room_target. A role sets
                     uses_team_rule = False to never make room.
    """
    name = '?'
    uses_team_rule = True

    def __init__(self, field, parameters=None):
        """
        Summary: Stores the field and the forbidden areas.
        Input: field, parameters (dict, may be empty)
        Output: -
        Additional info: field players may not enter either penalty area:
                         the enemy one by rule 4, ours by rule 5 (only one of
                         us may be in it, the goalkeeper).
        """
        self.field = field
        self.parameters = parameters or {}
        self.forbidden_areas = [field.own_penalty_area, field.enemy_penalty_area]
        self.make_room_until = -1.0
        self.rule_rest_until = -1.0
        self.make_room_target = (0.0, 0.0)

    def step(self, world):
        """
        Summary: One decision of the role.
        Input: world
        Output: (v, w, status)
        Additional info: first the team rule, then the role itself (play()).
        """
        command = None
        if self.uses_team_rule:
            command = self.make_room(world)
        if command is None:
            command = self.play(world)
        return command

    def make_room(self, world):
        """
        Summary: TEAM RULE: if all three of our robots are within CROWD_DISTANCE
                 of each other, the one furthest from the ball drives
                 MAKE_ROOM_DISTANCE away from the ball (for at most
                 MAKE_ROOM_TIME) and then lines up again with its role.
        Input: world
        Output: (v, w, status) while making room, otherwise None
        Additional info: every robot sees all poses, so all three reach the
                         same decision without messages. Afterwards the rule
                         rests for CROWD_RULE_REST_TIME.
        """
        me = world.my_track()
        ball = world.ball
        now = world.time
        command = None
        if now < self.make_room_until:
            # still making room
            target_x, target_y = self.make_room_target
            linear, angular = goto(me, target_x, target_y, reverse_allowed=True,
                                   slow_radius=MAKE_ROOM_SLOW_RADIUS)
            command = (linear, angular, {'mode': 'make_room'})
        elif now >= self.rule_rest_until:
            team = [me] + world.teammate_tracks()
            if len(team) == TEAM_SIZE:
                spread = max(math.hypot(first.x - second.x, first.y - second.y)
                             for first in team for second in team)
                furthest = max(team, key=lambda robot: math.hypot(robot.x - ball.x, robot.y - ball.y))
                if spread <= CROWD_DISTANCE and furthest is me:
                    # drive away from the ball
                    away_x, away_y = unit_vector(me.x - ball.x, me.y - ball.y)
                    target_x, target_y = self.field.clamp_inside(me.x + MAKE_ROOM_DISTANCE * away_x,
                                                                 me.y + MAKE_ROOM_DISTANCE * away_y,
                                                                 MAKE_ROOM_WALL_MARGIN)
                    self.make_room_target = (target_x, target_y)
                    self.make_room_until = now + MAKE_ROOM_TIME
                    self.rule_rest_until = now + CROWD_RULE_REST_TIME
                    linear, angular = goto(me, target_x, target_y, reverse_allowed=True,
                                           slow_radius=MAKE_ROOM_SLOW_RADIUS)
                    command = (linear, angular, {'mode': 'make_room'})
        return command

    def play(self, world):
        """
        Summary: The role itself (written by each role).
        Input: world
        Output: (v, w, status)
        Additional info: -
        """
        raise NotImplementedError


# ================================================================ A: attacker
class Attacker(Role):
    """
    Summary: Gets behind the ball on the line ball -> target and pushes.
    Additional info: in this order:
      1. PROTECT: in the last minute, when we lead, wait behind the middle line
         while the ball is in the enemy half.
      2. RETREAT: when the ball rolls towards our goal and we are on the enemy
         side of it, run back past the ball.
      3. WAIT: the ball is in a penalty area we may not enter: wait outside.
      Ball at a wall (no room behind it): push it along the wall towards the
      enemy side instead.
      4. BREAK A STAND-OFF: trying to play the ball but stuck next to it for
         1 s (an enemy robot in the way, or the ball jammed): back off 20 cm,
         then push the ball 60 degrees to the side away from the enemy for 2 s.
      5. PUSH: on the line, behind the ball and facing the target: DRIBBLE at
         0.45 m/s towards the shooting spot (the ball stays with the robot),
         SHOOT at full speed when the target is the goal.
      6. GO AROUND: on the wrong side of the ball: first to a point beside it.
      7. ALIGN: drive to the point behind the ball and face the target.
      The target is the enemy goal when the ball is in front of their area
      (aimed at the side the enemy keeper does not cover), otherwise the
      shooting spot in front of their area.
      The attacker never makes room (team rule). Members pushing, retreating,
      shooting, the stand-off timers and the aim side.
    """
    name = 'A'
    uses_team_rule = False

    def __init__(self, field, parameters=None):
        """
        Summary: Not pushing, not retreating.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.pushing = False
        self.retreating = False
        self.shooting = False
        self.aim_side = 1.0
        self.blocked_since = None
        self.back_off_until = -1.0
        self.side_push_until = -1.0
        self.side_push_sign = 1.0
        self.back_off_target = (0.0, 0.0)
        self.blocked_positions = (0.0, 0.0, 0.0, 0.0, 0.0)
        self.last_mode = ''

    def target(self, world, ball):
        """
        Summary: Where to push the ball.
        Input: world, ball position
        Output: target point (x, y)
        Additional info: a pushed ball rolls only about 1 m and we may not
                         enter their area, so a shot only reaches the goal when
                         it is taken straight from just in front of the area.
                         So the ball is first pushed to the shooting spot, and
                         at the enemy goal once it is in the shooting zone.
                         Sets self.shooting (True when the target is the goal).
        """
        target_point = SHOOTING_SPOT
        self.shooting = ball.x > SHOOT_ZONE_MIN_X and abs(ball.y) < SHOOT_ZONE_HALF_WIDTH
        if self.shooting:
            goal_x, goal_y = self.field.enemy_goal_center
            target_point = (goal_x, goal_y + self.aim_side_y(world))
        return target_point

    def aim_side_y(self, world):
        """
        Summary: Aims at the side of the goal the enemy keeper does not cover.
        Input: world
        Output: y offset of the aim point from the goal centre (m)
        Additional info: the enemy keeper is the enemy robot closest to the
                         enemy goal centre, if it is closer than KEEPER_SEARCH_DISTANCE.
                         Keeper at y > 0 -> aim at y = -AIM_SIDE_Y, and the
                         other way round. The side only changes when the keeper
                         is more than AIM_SIDE_HYSTERESIS past the middle, so
                         the aim does not flicker. No keeper found (or the
                         ROS parameter aim_side is false): aim at the centre.
        """
        offset = 0.0
        goal_x, goal_y = self.field.enemy_goal_center
        enemies = world.enemy_tracks()
        if self.parameters.get('aim_side', AIM_AT_KEEPER_SIDE) and enemies:
            keeper = min(enemies, key=lambda robot: math.hypot(robot.x - goal_x, robot.y - goal_y))
            if math.hypot(keeper.x - goal_x, keeper.y - goal_y) < KEEPER_SEARCH_DISTANCE:
                if keeper.y > AIM_SIDE_HYSTERESIS:
                    self.aim_side = -1.0
                elif keeper.y < -AIM_SIDE_HYSTERESIS:
                    self.aim_side = 1.0
                offset = self.aim_side * AIM_SIDE_Y
        return offset

    def play(self, world):
        """
        Summary: One decision of the attacker (see the class description).
        Input: world
        Output: (v, w, status)
        Additional info: the attacker plays the ball where it will be after
                         BALL_LOOKAHEAD_TIME (aggressive).
        """
        field = self.field
        me = world.my_track()
        ball = world.ball
        # where the ball will be after the look-ahead time
        predicted_x = ball.x + ball.velocity_x * BALL_LOOKAHEAD_TIME
        predicted_y = ball.y + ball.velocity_y * BALL_LOOKAHEAD_TIME
        future_ball = Point(*field.clamp_inside(predicted_x, predicted_y, PREDICTION_WALL_MARGIN))

        # push direction: towards the target, or to the side after a stand-off
        target_x, target_y = self.target(world, future_ball)
        push_x, push_y = unit_vector(target_x - future_ball.x, target_y - future_ball.y)
        push_x, push_y = self.along_wall(future_ball, push_x, push_y)
        self.check_standoff(world, me, future_ball, push_x, push_y)
        if world.time < self.side_push_until:
            push_x, push_y = self.side_direction(push_x, push_y)
            self.shooting = False

        # geometry of the robot relative to the ball and the push direction
        offset_x = me.x - future_ball.x
        offset_y = me.y - future_ball.y
        behind = -dot_product(offset_x, offset_y, push_x, push_y)      # > 0: we are behind the ball
        side = cross_product(push_x, push_y, offset_x, offset_y)        # distance from the push line
        heading_error = wrap_angle(math.atan2(push_y, push_x) - me.heading)
        distance = math.hypot(offset_x, offset_y)

        command = self.protect_lead(world, me, ball)
        if command is None:
            command = self.retreat(world, me, ball)
        if command is None:
            command = self.wait_if_ball_in_area(world, future_ball, push_x, push_y)
        if command is None:
            command = self.back_off(world, me)
        if command is None:
            command = self.push(me, future_ball, push_x, push_y, behind, side, heading_error, distance)
        if command is None:
            command = self.go_around(world, future_ball, push_x, push_y, behind, side)
        if command is None:
            command = self.align(world, me, future_ball, push_x, push_y)
        self.last_mode = command[2]['mode']
        return command

    def protect_lead(self, world, me, ball):
        """
        Summary: PROTECT: in the last minute, when we lead, the attacker stops
                 attacking. While the ball is in the enemy half it waits just
                 behind the middle line at the y of the ball, facing it.
        Input: world, our track, the ball
        Output: (v, w, status) or None when not protecting
        Additional info: in our half the normal rules still apply (retreat,
                         get behind the ball, push it away).
        """
        command = None
        last_minute = world.match_time() > MATCH_LENGTH - LATE_GAME_TIME
        leading = world.our_score > world.enemy_score
        if last_minute and leading and ball.x > 0.0:
            self.pushing = False
            self.retreating = False
            wait_x = PROTECT_X
            wait_y = clamp(ball.y, -PROTECT_MAX_Y, PROTECT_MAX_Y)
            if math.hypot(wait_x - me.x, wait_y - me.y) > WAIT_TOLERANCE:
                linear, angular = drive_to(world, self.forbidden_areas, wait_x, wait_y, reverse_allowed=True)
            else:
                linear, angular = turn_to(me, math.atan2(ball.y - me.y, ball.x - me.x))
            command = (linear, angular, {'mode': 'protect'})
        return command

    def retreat(self, world, me, ball):
        """
        Summary: RETREAT: the ball rolls towards our goal (the enemy attacks)
                 and we are on the enemy side of it: run straight back behind
                 the middle line and past the ball.
        Input: world, our track, the ball
        Output: (v, w, status) or None when not retreating
        Additional info: the target is RETREAT_BEHIND_BALL goal-side of the
                         ball and RETREAT_BESIDE_BALL beside it (so we do not
                         touch it), never inside our area. The robot drives
                         backwards when that is quicker. The retreat ends when
                         we are goal-side of the ball or the ball stops coming.
        """
        command = None
        if self.retreating:
            self.retreating = ball.velocity_x < -RETREAT_STOP_SPEED and me.x > ball.x - RETREAT_DONE_MARGIN
        elif not self.pushing:
            self.retreating = ball.velocity_x < -RETREAT_START_SPEED and me.x > ball.x - RETREAT_START_MARGIN
        if self.retreating:
            side = 1.0 if me.y >= ball.y else -1.0
            retreat_x = max(min(RETREAT_MIDDLE_X, ball.x - RETREAT_BEHIND_BALL), RETREAT_MIN_X)
            retreat_y = clamp(ball.y + RETREAT_BESIDE_BALL * side, -RETREAT_MAX_Y, RETREAT_MAX_Y)
            retreat_x, retreat_y = self.field.clamp_inside(retreat_x, retreat_y, RETREAT_WALL_MARGIN)
            linear, angular = drive_to(world, self.forbidden_areas, retreat_x, retreat_y,
                                       reverse_allowed=True, slow_radius=RETREAT_SLOW_RADIUS,
                                       tolerance=NO_TOLERANCE)
            command = (linear, angular, {'mode': 'retreat'})
        return command

    def wait_if_ball_in_area(self, world, ball, push_x, push_y):
        """
        Summary: WAIT: the ball is in a penalty area, where only the goalkeepers
                 may play it: wait outside, behind the ball.
        Input: world, ball position, push direction
        Output: (v, w, status) or None when the ball is not in an area
        Additional info: not while pushing: then we keep pushing and the
                         safety filter stops us exactly at the edge of their
                         area, so the ball gets the most speed.
        """
        command = None
        in_area = (self.field.own_penalty_area.contains(ball.x, ball.y, BALL_IN_AREA_MARGIN) or
                   self.field.enemy_penalty_area.contains(ball.x, ball.y, BALL_IN_AREA_MARGIN))
        if in_area and not self.pushing:
            wait_x = ball.x - WAIT_BEHIND_BALL * push_x
            wait_y = ball.y - WAIT_BEHIND_BALL * push_y
            command = self.wait_outside(world, wait_x, wait_y, ball)
        return command

    def push(self, me, ball, push_x, push_y, behind, side, heading_error, distance):
        """
        Summary: PUSH: drive through the ball; DRIBBLE_SPEED towards the
                 shooting spot, full speed for the shot at the goal.
        Input: our track, ball position, push direction, our position relative
               to the ball (behind, side, distance) and heading error
        Output: (v, w, status) or None when not pushing
        Additional info: aggressive: the push starts with a rough alignment
                         (PUSH_START_SIDE, PUSH_START_HEADING) and from up to
                         PUSH_START_DISTANCE, and only stops when the ball is
                         clearly lost. While pushing, the robot steers at a
                         point PUSH_AIM_AHEAD past the ball on the push line.
        """
        command = None
        if self.pushing:
            lost_ball = behind < PUSH_STOP_BEHIND or abs(side) > PUSH_STOP_SIDE or distance > PUSH_STOP_DISTANCE
            self.pushing = not lost_ball
        else:
            self.pushing = (behind > PUSH_START_BEHIND and abs(side) < PUSH_START_SIDE and
                            abs(heading_error) < PUSH_START_HEADING and distance < PUSH_START_DISTANCE)
        if self.pushing:
            aim_x = ball.x + PUSH_AIM_AHEAD * push_x
            aim_y = ball.y + PUSH_AIM_AHEAD * push_y
            aim_error = wrap_angle(math.atan2(aim_y - me.y, aim_x - me.x) - me.heading)
            # dribble gently towards the shooting spot, shoot at full speed
            push_speed = DRIBBLE_SPEED
            mode = 'dribble'
            if self.shooting:
                push_speed = MAX_LINEAR_SPEED
                mode = 'shoot'
            linear = push_speed * max(0.0, math.cos(aim_error)) ** PUSH_SPEED_EXPONENT
            angular = clamp(PUSH_TURN_GAIN * aim_error, -MAX_ANGULAR_SPEED, MAX_ANGULAR_SPEED)
            command = (linear, angular, {'mode': mode})
        return command

    def along_wall(self, ball, push_x, push_y):
        """
        Summary: Ball at a wall: push it along the wall towards the enemy side.
        Input: ball position, wanted push direction
        Output: push direction (unit vector)
        Additional info: to push the ball in the wanted direction the robot
                         must stand behind it; when that point is outside the
                         field (the ball lies at a wall), the robot could
                         never get there and would circle the ball forever.
                         Then the ball is pushed along the wall instead: the
                         wall direction that points towards the enemy goal
                         (at an end wall: towards the middle of the field).
        """
        behind_x = ball.x - BEHIND_BALL_DISTANCE * push_x
        behind_y = ball.y - BEHIND_BALL_DISTANCE * push_y
        result = (push_x, push_y)
        if not self.field.inside(behind_x, behind_y, ROBOT_RADIUS):
            distance, normal_x, normal_y = self.field.wall_distance(ball.x, ball.y)
            # the two directions along the wall: (-n_y, n_x) and (n_y, -n_x)
            along_x = -normal_y
            along_y = normal_x
            if abs(along_x) > MIN_TOWARDS_GOAL:
                if along_x < 0.0:
                    along_x = -along_x
                    along_y = -along_y
            elif along_y * ball.y > 0.0:
                along_y = -along_y
            result = (along_x, along_y)
        return result

    def check_standoff(self, world, me, ball, push_x, push_y):
        """
        Summary: Detects a stand-off at the ball and starts the back-off.
        Input: world, our track, ball position, push direction
        Output: -
        Additional info: stand-off = we are trying to play the ball (last
                         mode align, go_around, dribble or shoot), we are next
                         to the ball, and in STANDOFF_TIME neither we nor the
                         ball moved more than STANDOFF_MAX_MOVE. (Comparing
                         positions over 1 s is much less sensitive to camera
                         noise than a speed estimate.) Turning on the spot
                         (more than STANDOFF_MAX_TURN) is not a stand-off. That happens when an enemy robot is in
                         the way (the safety filter holds us) or the ball is
                         jammed against a robot or a wall. Then: back off
                         BACK_OFF_DISTANCE away from the ball for at most
                         BACK_OFF_DURATION, and push to the side until
                         SIDE_PUSH_DURATION later. The side is away from the
                         enemy robot closest to the ball.
        """
        now = world.time
        near_ball = math.hypot(ball.x - me.x, ball.y - me.y) < STANDOFF_BALL_DISTANCE
        playing_ball = self.last_mode in ('align', 'go_around', 'dribble', 'shoot')
        busy = now < self.side_push_until or self.retreating
        if near_ball and playing_ball and not busy:
            if self.blocked_since is None:
                # start watching: remember where we and the ball are
                self.blocked_since = now
                self.blocked_positions = (me.x, me.y, me.heading, world.ball.x, world.ball.y)
            elif now - self.blocked_since > STANDOFF_TIME:
                start_x, start_y, start_heading, ball_start_x, ball_start_y = self.blocked_positions
                robot_moved = math.hypot(me.x - start_x, me.y - start_y)
                turned = abs(math.atan2(math.sin(me.heading - start_heading),
                                        math.cos(me.heading - start_heading)))
                ball_moved = math.hypot(world.ball.x - ball_start_x, world.ball.y - ball_start_y)
                self.blocked_since = None
                if robot_moved < STANDOFF_MAX_MOVE and ball_moved < STANDOFF_MAX_MOVE \
                        and turned < STANDOFF_MAX_TURN:
                    self.start_back_off(world, me, ball, push_x, push_y)
        else:
            self.blocked_since = None

    def start_back_off(self, world, me, ball, push_x, push_y):
        """
        Summary: Starts breaking a stand-off: chooses the side and the back-off point.
        Input: world, our track, ball position, push direction
        Output: -
        Additional info: the side is away from the enemy robot closest to the
                         ball, but never backwards towards our goal.
        """
        now = world.time
        # side away from the enemy robot closest to the ball
        enemies = world.enemy_tracks()
        enemy_side = 0.0
        if enemies:
            enemy = min(enemies, key=lambda robot: math.hypot(robot.x - ball.x, robot.y - ball.y))
            enemy_side = cross_product(push_x, push_y, enemy.x - ball.x, enemy.y - ball.y)
        self.side_push_sign = -1.0 if enemy_side > 0.0 else 1.0
        # never push the ball backwards towards our goal: then the other side
        if self.side_direction(push_x, push_y)[0] < SIDE_PUSH_MIN_FORWARD:
            self.side_push_sign = -self.side_push_sign
        away_x, away_y = unit_vector(me.x - ball.x, me.y - ball.y)
        self.back_off_target = self.field.clamp_inside(me.x + BACK_OFF_DISTANCE * away_x,
                                                       me.y + BACK_OFF_DISTANCE * away_y,
                                                       AROUND_WALL_MARGIN)
        self.back_off_until = now + BACK_OFF_DURATION
        self.side_push_until = self.back_off_until + SIDE_PUSH_DURATION
        self.pushing = False

    def side_direction(self, push_x, push_y):
        """
        Summary: The push direction turned by SIDE_PUSH_ANGLE to the chosen side.
        Input: push direction
        Output: turned direction (unit vector)
        Additional info: -
        """
        angle = math.atan2(push_y, push_x) + self.side_push_sign * SIDE_PUSH_ANGLE
        return math.cos(angle), math.sin(angle)

    def back_off(self, world, me):
        """
        Summary: First part of breaking a stand-off: drive BACK_OFF_DISTANCE
                 away from the ball (usually backwards).
        Input: world, our track
        Output: (v, w, status) while backing off, otherwise None
        Additional info: moving away from the other robots is always allowed
                         by the safety filter.
        """
        command = None
        if world.time < self.back_off_until:
            target_x, target_y = self.back_off_target
            if math.hypot(target_x - me.x, target_y - me.y) > BACK_OFF_TOLERANCE:
                linear, angular = goto(me, target_x, target_y, reverse_allowed=True,
                                       slow_radius=BACK_OFF_SLOW_RADIUS)
                command = (linear, angular, {'mode': 'back_off'})
            else:
                self.back_off_until = world.time
        return command

    def go_around(self, world, ball, push_x, push_y, behind, side):
        """
        Summary: GO AROUND: we are on the wrong side of the ball (in front of
                 it): first drive to a point beside the ball.
        Input: world, ball position, push direction, behind, side
        Output: (v, w, status) or None when we are behind the ball
        Additional info: the point is on the side we are already on, so the
                         robot never pushes the ball towards our own goal.
        """
        command = None
        if behind < WRONG_SIDE_LIMIT:
            side_sign = 1.0 if side >= 0.0 else -1.0
            # perpendicular to the push direction, on our side
            normal_x = -push_y * side_sign
            normal_y = push_x * side_sign
            around_x = ball.x + AROUND_SIDE_OFFSET * normal_x - AROUND_BACK_OFFSET * push_x
            around_y = ball.y + AROUND_SIDE_OFFSET * normal_y - AROUND_BACK_OFFSET * push_y
            around_x, around_y = self.field.clamp_inside(around_x, around_y, AROUND_WALL_MARGIN)
            linear, angular = drive_to(world, self.forbidden_areas, around_x, around_y,
                                       slow_radius=PASS_THROUGH_SLOW_RADIUS, tolerance=NO_TOLERANCE)
            command = (linear, angular, {'mode': 'go_around'})
        return command

    def align(self, world, me, ball, push_x, push_y):
        """
        Summary: ALIGN: drive to the point BEHIND_BALL_DISTANCE behind the ball
                 on the push line, then turn to face the target.
        Input: world, our track, ball position, push direction
        Output: (v, w, status)
        Additional info: -
        """
        behind_x = ball.x - BEHIND_BALL_DISTANCE * push_x
        behind_y = ball.y - BEHIND_BALL_DISTANCE * push_y
        behind_x, behind_y = self.field.clamp_inside(behind_x, behind_y, AROUND_WALL_MARGIN)
        if math.hypot(behind_x - me.x, behind_y - me.y) > ALIGN_TOLERANCE:
            linear, angular = drive_to(world, self.forbidden_areas, behind_x, behind_y,
                                       slow_radius=ALIGN_SLOW_RADIUS)
        else:
            linear, angular = turn_to(me, math.atan2(push_y, push_x))
        return linear, angular, {'mode': 'align'}

    def wait_outside(self, world, wait_x, wait_y, ball):
        """
        Summary: Stands at a waiting point outside the areas, facing the ball.
        Input: world, waiting point, ball position
        Output: (v, w, status)
        Additional info: the point is moved out of the areas so that the robot
                         keeps WAIT_AREA_GAP (15 cm of space): a bump does not
                         shove it into the area.
        """
        for area in self.forbidden_areas:
            distance, normal_x, normal_y = area.signed_distance(wait_x, wait_y)
            if distance < WAIT_AREA_GAP:
                wait_x += (WAIT_AREA_GAP - distance) * normal_x
                wait_y += (WAIT_AREA_GAP - distance) * normal_y
        me = world.my_track()
        if math.hypot(wait_x - me.x, wait_y - me.y) > WAIT_TOLERANCE:
            linear, angular = drive_to(world, self.forbidden_areas, wait_x, wait_y, reverse_allowed=True)
        else:
            linear, angular = turn_to(me, math.atan2(ball.y - me.y, ball.x - me.x))
        return linear, angular, {'mode': 'wait'}


# ============================================================== B: goalkeeper
class Goalkeeper(Role):
    """
    Summary: Three behaviours, chosen by where the ball is:
      HOME    ball outside our third: wait a little in front of our goal
              (x = -2.7), copying the y of the ball (at most 0.45 m to each
              side, so it stays between the posts), facing the ball.
      CHARGE  ball in our third (x < -1): drive straight at the ball. Coming
              from the goal, the keeper pushes the ball away from the goal. It
              aims at the back of the ball so the ball goes 45 degrees towards
              the nearest side line, not into the middle. If that would push
              the ball into our own goal, it blocks instead.
      BLOCK   ball in the last fifth (x < -1.8) and an enemy robot has it
              (closer than 0.6 m): stand right in front of the goal line
              (x = -2.80) on the line enemy robot -> ball -> goal, where its
              shot would go.
    Additional info: members home_x, block_x, deep_x, block_max_y, charging.
                     The goalkeeper may enter our area, only the enemy area is
                     forbidden.
    """
    name = 'B'

    def __init__(self, field, parameters=None):
        """
        Summary: Computes the lines the keeper uses.
        Input: field, parameters (keeper_offset may be set as ROS parameter)
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.forbidden_areas = [field.enemy_penalty_area]
        self.home_x = -field.half_length + self.parameters.get('keeper_offset', KEEPER_HOME_OFFSET)
        # when blocking, the keeper stands right in front of the goal line, so
        # the ball (10 cm wide) cannot roll between it and the line
        self.block_x = -field.half_length + ROBOT_RADIUS + KEEPER_BLOCK_GAP
        self.deep_x = -field.half_length + 2.0 * field.half_length / DEEP_FRACTION
        self.block_max_y = field.goal_half_width - ROBOT_RADIUS + KEEPER_POST_OVERLAP
        self.charging = False

    def enemy_with_ball(self, world):
        """
        Summary: The enemy robot that "has" the ball.
        Input: world
        Output: its Track, or None if no enemy is closer than ENEMY_HAS_BALL_DISTANCE
        Additional info: -
        """
        ball = world.ball
        closest = None
        closest_distance = ENEMY_HAS_BALL_DISTANCE
        for enemy in world.enemy_tracks():
            distance = math.hypot(enemy.x - ball.x, enemy.y - ball.y)
            if distance < closest_distance:
                closest = enemy
                closest_distance = distance
        return closest

    def block_point(self, ball, direction_x, direction_y):
        """
        Summary: Where the line from the ball along a direction crosses the
                 blocking line x = block_x.
        Input: ball position, direction (unit vector)
        Output: blocking point (x, y)
        Additional info: y is limited to block_max_y, so the keeper still
                         covers the post. If the line does not point at our
                         goal, the keeper stands at the y of the ball.
        """
        block_y = ball.y
        towards_goal = direction_x < -MIN_TOWARDS_GOAL
        if towards_goal and ball.x > self.block_x + BLOCK_BALL_MARGIN:
            block_y = ball.y + (self.block_x - ball.x) / direction_x * direction_y
        return self.block_x, clamp(block_y, -self.block_max_y, self.block_max_y)

    def pushes_into_goal(self, me, point):
        """
        Summary: Would driving from the keeper straight at a point push the
                 ball into our own goal?
        Input: our track, the point we drive at
        Output: True or False
        Additional info: the line keeper -> point is continued to our goal
                         line; True if it meets it between the posts.
        """
        result = False
        delta_x = point.x - me.x
        delta_y = point.y - me.y
        if delta_x < -OWN_GOAL_DIRECTION_LIMIT:
            goal_line_y = point.y + (-self.field.half_length - point.x) / delta_x * delta_y
            result = abs(goal_line_y) < self.field.goal_half_width + OWN_GOAL_MARGIN
        return result

    def play(self, world):
        """
        Summary: One decision of the goalkeeper (see the class description).
        Input: world
        Output: (v, w, status)
        Additional info: hysteresis: charging starts at x < -1.0 and stops
                         only at x > -0.9, so the keeper does not flicker.
        """
        field = self.field
        me = world.my_track()
        ball = world.ball
        goal_x, goal_y = field.own_goal_center
        charge_limit = -FIELD_THIRD_X
        if self.charging:
            charge_limit = -FIELD_THIRD_X + CHARGE_HYSTERESIS
        self.charging = ball.x < charge_limit
        enemy = self.enemy_with_ball(world)
        # aim point for a clearance 45 degrees towards the nearest side line
        side_sign = 1.0 if ball.y >= 0.0 else -1.0
        clear_x = math.cos(CLEAR_ANGLE)
        clear_y = side_sign * math.sin(CLEAR_ANGLE)
        aim = Point(ball.x - CLEAR_AIM_OFFSET * clear_x, ball.y - CLEAR_AIM_OFFSET * clear_y)
        if self.pushes_into_goal(me, aim):
            aim = Point(ball.x, ball.y)                    # never risk an own goal: hit the centre

        if ball.x < self.deep_x and enemy is not None:
            # BLOCK the shot line enemy -> ball -> goal
            shot_x, shot_y = unit_vector(ball.x - enemy.x, ball.y - enemy.y)
            target_x, target_y = self.block_point(ball, shot_x, shot_y)
            mode = 'block'
        elif self.charging and not self.pushes_into_goal(me, ball):
            # CHARGE at the back of the ball, full speed
            target_x, target_y = aim.x, aim.y
            mode = 'charge'
        elif self.charging:
            # the ball is between us and our goal: block the line ball -> goal centre
            shot_x, shot_y = unit_vector(goal_x - ball.x, goal_y - ball.y)
            target_x, target_y = self.block_point(ball, shot_x, shot_y)
            mode = 'block'
        else:
            # HOME, following the ball sideways
            target_x = self.home_x
            target_y = clamp(ball.y, -KEEPER_HOME_MAX_Y, KEEPER_HOME_MAX_Y)
            mode = 'home'
        return self.move(me, ball, target_x, target_y, mode)

    def move(self, me, ball, target_x, target_y, mode):
        """
        Summary: Drives the keeper to its target.
        Input: our track, ball, target point, mode
        Output: (v, w, status)
        Additional info: charging: straight at the target at full speed.
                         Otherwise: if the ball lies on the way, pass beside it;
                         at the target, face the ball.
        """
        clearance = ROBOT_BALL_CONTACT_DISTANCE + BALL_ON_PATH_MARGIN
        ball_on_path = distance_point_to_segment(me.x, me.y, target_x, target_y, ball.x, ball.y) < clearance
        if mode == 'charge':
            linear, angular = goto(me, target_x, target_y, slow_radius=CHARGE_SLOW_RADIUS, tolerance=NO_TOLERANCE)
        elif ball_on_path:
            side_sign = 1.0 if me.y >= ball.y else -1.0
            around_y = ball.y + side_sign * (ROBOT_BALL_CONTACT_DISTANCE + AROUND_BALL_CLEARANCE)
            linear, angular = goto(me, ball.x, around_y, reverse_allowed=True,
                                   slow_radius=PASS_THROUGH_SLOW_RADIUS, tolerance=NO_TOLERANCE)
            mode = 'around_ball'
        elif math.hypot(target_x - me.x, target_y - me.y) > KEEPER_TOLERANCE:
            linear, angular = goto(me, target_x, target_y, reverse_allowed=True, slow_radius=KEEPER_SLOW_RADIUS)
        else:
            linear, angular = turn_to(me, math.atan2(ball.y - me.y, ball.x - me.x))
        return linear, angular, {'mode': mode}


# ================================================================ C: defender
class Defender(Role):
    """
    Summary: Stands on the SHOT LINE of the enemy attacker:
      1. The enemy attacker is the enemy robot closest to the ball; its shot
         line is the line enemy attacker -> ball, continued towards our goal
         (if it does not point at our goal: the line ball -> our goal centre).
      2. The defender stands where that line crosses its line just in front of
         our penalty area. When the ball is in the middle third it steps up to
         STEP_UP_BEHIND_BALL behind the ball.
      3. It keeps ATTACKER_LINE_GAP away from the line ball -> our attacker, so
         it is never right behind our own attacker.
      4. If the ball is behind its line, the ball is for the keeper: it stays
         on its line, BESIDE_BALL_DISTANCE beside the ball.
      It never chases the ball; it blocks with its body and faces the ball.
    Additional info: member line_x.
    """
    name = 'C'

    def __init__(self, field, parameters=None):
        """
        Summary: Computes the defender line.
        Input: field, parameters
        Output: -
        Additional info: line = front edge of our area + robot radius + 15 cm,
                         so a bump does not shove the defender into the area.
        """
        super().__init__(field, parameters)
        self.line_x = field.own_penalty_area.x_max + ROBOT_RADIUS + DEFENDER_LINE_GAP

    def play(self, world):
        """
        Summary: One decision of the defender (see the class description).
        Input: world
        Output: (v, w, status)
        Additional info: -
        """
        field = self.field
        me = world.my_track()
        ball = world.ball
        goal_x, goal_y = field.own_goal_center

        # x: our line, or step up when the ball is in the middle third
        stand_x = self.line_x
        mode = 'shot_line'
        if -FIELD_THIRD_X < ball.x < FIELD_THIRD_X:
            stand_x = clamp(ball.x - STEP_UP_BEHIND_BALL, self.line_x, STEP_UP_MAX_X)
            mode = 'step_up'

        if ball.x < stand_x + BALL_BEHIND_LINE_MARGIN:
            # ball behind our line: leave it to the keeper, stay beside it
            side_sign = 1.0 if me.y >= ball.y else -1.0
            stand_y = ball.y + BESIDE_BALL_DISTANCE * side_sign
            mode = 'beside'
        else:
            # y: where the shot line of the enemy attacker crosses our x
            shot_x, shot_y = unit_vector(goal_x - ball.x, goal_y - ball.y)
            enemies = world.enemy_tracks()
            if enemies:
                enemy = min(enemies, key=lambda robot: math.hypot(robot.x - ball.x, robot.y - ball.y))
                enemy_shot_x, enemy_shot_y = unit_vector(ball.x - enemy.x, ball.y - enemy.y)
                if enemy_shot_x < -MIN_TOWARDS_GOAL:
                    shot_x = enemy_shot_x
                    shot_y = enemy_shot_y
            stand_y = ball.y
            if shot_x < -MIN_TOWARDS_GOAL:
                stand_y = ball.y + (stand_x - ball.x) / shot_x * shot_y
            stand_y = self.away_from_attacker_line(world, ball, stand_x, stand_y)
        stand_y = clamp(stand_y, -DEFENDER_MAX_Y, DEFENDER_MAX_Y)
        stand_x, stand_y = field.clamp_inside(stand_x, stand_y, DEFENDER_WALL_MARGIN)

        # drive there, then face the ball
        if math.hypot(stand_x - me.x, stand_y - me.y) > DEFENDER_TOLERANCE:
            linear, angular = drive_to(world, self.forbidden_areas, stand_x, stand_y,
                                       reverse_allowed=True, slow_radius=DEFENDER_SLOW_RADIUS)
        else:
            linear, angular = turn_to(me, math.atan2(ball.y - me.y, ball.x - me.x))
        return linear, angular, {'mode': mode}

    def away_from_attacker_line(self, world, ball, stand_x, stand_y):
        """
        Summary: Keeps the defender ATTACKER_LINE_GAP away from the line
                 ball -> our attacker (continued behind the attacker).
        Input: world, ball, the planned point
        Output: the corrected y of the point
        Additional info: our attacker = the teammate closest to the ball that
                         is outside our area. The point is moved along y until
                         its distance from the line is the gap.
        """
        result_y = stand_y
        teammates = [robot for robot in world.teammate_tracks()
                     if not self.field.own_penalty_area.contains(robot.x, robot.y, ROBOT_RADIUS)]
        if teammates:
            attacker = min(teammates, key=lambda robot: math.hypot(robot.x - ball.x, robot.y - ball.y))
            line_x, line_y = unit_vector(attacker.x - ball.x, attacker.y - ball.y)
            point_x = stand_x - ball.x
            point_y = stand_y - ball.y
            behind_attacker = dot_product(point_x, point_y, line_x, line_y) > 0.0
            off_line = cross_product(line_x, line_y, point_x, point_y)
            if behind_attacker and abs(off_line) < ATTACKER_LINE_GAP:
                side_sign = 1.0 if off_line >= 0.0 else -1.0
                slope_sign = 1.0 if line_x >= 0.0 else -1.0
                # moving the point along y changes its distance by line_x per metre
                shift = (ATTACKER_LINE_GAP - abs(off_line)) / max(abs(line_x), MIN_LINE_SLOPE)
                result_y = stand_y + side_sign * slope_sign * shift
        return result_y


# ====================================================== opponent for testing
class Chaser(Attacker):
    """
    Summary: Careless TEST opponent: an attacker that ignores the other robots
             (the safety filter for robots is switched off for it).
    Additional info: not part of our strategy.
    """
    name = 'chaser'
    uses_team_rule = False

    def __init__(self, field, parameters=None):
        """
        Summary: Like the attacker, but only the enemy area is forbidden.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.forbidden_areas = [field.enemy_penalty_area]


class Idle(Role):
    """
    Summary: A robot that stands still (for tests).
    Additional info: -
    """
    name = 'idle'
    uses_team_rule = False

    def play(self, world):
        """
        Summary: Stand still.
        Input: world
        Output: (0, 0, status)
        Additional info: -
        """
        return 0.0, 0.0, {'mode': 'idle'}


ROLES = {'A': Attacker, 'B': Goalkeeper, 'C': Defender, 'chaser': Chaser, 'idle': Idle}
