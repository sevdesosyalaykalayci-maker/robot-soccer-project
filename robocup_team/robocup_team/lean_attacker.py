"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: LEAN ATTACKER (role 'L') for the real robots, with ONE continuous
         control law instead of switching modes.
         Switching between "drive to a point", "turn on the spot" and "push"
         (the rotate - translate - rotate scheme) makes the robot stop, turn
         and start again, and with the camera delay it overshoots at every
         switch. Here the robot always drives towards one CARROT point, and the
         carrot slides smoothly with the situation:
           - far from the push line:  carrot BEHIND the ball (on the line
                                      enemy goal -> ball)
           - ball in the way:         carrot moves to the SIDE of the ball
           - behind the ball, on line: carrot moves THROUGH the ball towards
                                      the goal (= pushing)
         The weights between these points change gradually with the robot's
         position, so there are no jumps. The carrot is also smoothed over
         time (ball noise). The steering is the go-to-point law
           w = k * alpha,   v = v_max * cos(alpha)^2
         (alpha = heading error to the carrot): the robot turns more and
         drives slower when the carrot is to the side, and it never has to
         "arrive" anywhere (no spinning at a target point).
         Close to the enemy penalty area, pushing straight at the goal, the
         speed rises smoothly to the shot speed, so the ball rolls in.
         The 'mode' in the status only tells the dominant part (for the log).
         Everything is in the TEAM FRAME (enemy goal at +x).
"""
import math

from .geom import clamp, distance_point_to_segment, unit_vector, wrap_angle
from .motion import goto, turn_to
from .parameters import (AVOID_CLEARANCE, AVOID_CLOSE, AVOID_DISTANCE, AVOID_IGNORE_NEAR_BALL, AVOID_WIDTH,
                         LEAN_AROUND_DISTANCE, LEAN_BEHIND_DISTANCE, LEAN_CARROT_SMOOTHING,
                         LEAN_ENEMY_BALL_DISTANCE, LEAN_INTERCEPT_TIME, LEAN_LINE_WIDTH, LEAN_OVERSTEER,
                         LEAN_OVERSTEER_LIMIT, LEAN_PUSH_SPEED, LEAN_RETREAT_LINE, LEAN_SHADOW_DISTANCE,
                         LEAN_SHOT_ANGLE, LEAN_SHOT_SPEED, LEAN_SHOT_ZONE, LEAN_SPEED, LEAN_SPOT_GAP,
                         LEAN_SPOT_RADIUS, LEAN_THROUGH_DISTANCE, LEAN_TURN_GAIN, LEAN_WAIT_GAP,
                         LEAN_WALL_DISTANCE)
from .roles import ROLES, Role


def blend(first, second, weight):
    """
    Summary: Linear blend of two points.
    Input: points first, second (x, y), weight 0..1 (0 = first, 1 = second)
    Output: (x, y)
    Additional info: -
    """
    return (first[0] + weight * (second[0] - first[0]), first[1] + weight * (second[1] - first[1]))


def avoid_robots(world, me, point):
    """
    Summary: Bends a steering target around the robot that is in our way.
    Input: world, our track, the target point
    Output: the (possibly moved) target (x, y)
    Additional info: "in the way" = another robot or obstacle, closer than
                     AVOID_DISTANCE, in front of us and within AVOID_WIDTH of
                     the straight line to the target. Of those the closest
                     one counts. Robots close to the ball are NOT avoided
                     (AVOID_IGNORE_NEAR_BALL): there we fight for the ball,
                     and avoiding them sent our robot away from the ball.
                     The target is blended towards a PASS POINT
                     AVOID_CLEARANCE beside that robot (on the side where our
                     line passes it) - the closer the robot, the more. Very
                     close (the safety filter already holds us) the target is
                     a point straight to the side of us, so the robot turns
                     away and can drive again. The safety filter stays the
                     last guard; this only makes the robot drive AROUND.
    """
    to_x, to_y = point[0] - me.x, point[1] - me.y
    length = math.hypot(to_x, to_y)
    if length < 0.05:
        return point
    along_x, along_y = to_x / length, to_y / length
    blocking = None
    ball = world.ball
    for _, other in world.other_robots():
        if math.hypot(other.x - ball.x, other.y - ball.y) < AVOID_IGNORE_NEAR_BALL:
            # a robot at the ball is our opponent for the ball: we must go
            # there anyway (the safety filter still prevents a collision)
            continue
        offset_x, offset_y = other.x - me.x, other.y - me.y
        ahead = offset_x * along_x + offset_y * along_y
        side = -offset_x * along_y + offset_y * along_x
        distance = math.hypot(offset_x, offset_y)
        if 0.0 < ahead < length + 0.3 and abs(side) < AVOID_WIDTH and distance < AVOID_DISTANCE:
            if blocking is None or distance < blocking[0]:
                blocking = (distance, other, side)
    if blocking is None:
        return point
    distance, other, side = blocking
    # pass on the side where the line already is (left of the robot if it
    # is right of our line, and the other way round)
    away = -1.0 if side > 0.0 else 1.0
    left_x, left_y = -along_y, along_x
    pass_point = (other.x + away * AVOID_CLEARANCE * left_x, other.y + away * AVOID_CLEARANCE * left_y)
    strength = clamp((AVOID_DISTANCE - distance) / (AVOID_DISTANCE - AVOID_CLOSE), 0.0, 1.0)
    target = blend(point, pass_point, strength)
    # very close: first turn away to the side
    if distance < AVOID_CLOSE:
        direction_x, direction_y = (other.x - me.x) / distance, (other.y - me.y) / distance
        side_x, side_y = -direction_y, direction_x
        if side_x * left_x * away + side_y * left_y * away < 0.0:
            side_x, side_y = -side_x, -side_y
        target = (me.x + 0.5 * side_x, me.y + 0.5 * side_y)
    return target


class LeanAttacker(Role):
    """
    Summary: Attacker for the real robots with one smooth control law (see the file header).
    Additional info: members carrot (smoothed target point or None), side
                     (+1/-1, the side we pass the ball on, kept while we pass
                     it), push_memory (smoothed push weight 0..1).
    """
    name = 'L'
    uses_team_rule = False

    def __init__(self, field, parameters=None):
        """
        Summary: No carrot yet.
        Input: field, parameters
        Output: -
        Additional info: lean_speed / lean_push_speed can come from the ROS parameters.
        """
        super().__init__(field, parameters)
        self.speed = self.parameters.get('lean_speed', LEAN_SPEED)
        self.push_speed = self.parameters.get('lean_push_speed', LEAN_PUSH_SPEED)
        self.shot_speed = self.parameters.get('lean_shot_speed', LEAN_SHOT_SPEED)
        # changed by the shooting zone attacker Z2 (team_zones.py), otherwise as before
        self.push_boost = 1.0
        self.shot_zone = LEAN_SHOT_ZONE
        self.shot_angle = LEAN_SHOT_ANGLE
        self.avoid = self.parameters.get('avoid_robots', True)
        self.carrot = None
        self.side = 0.0
        self.push_memory = 0.0

    def play(self, world):
        """
        Summary: One decision.
        Input: world
        Output: (v, w, status)
        Additional info: ball_play() decides, steer() drives to the carrot.
        """
        command, carrot, max_speed, mode = self.ball_play(world)
        if command is not None:
            return command
        if self.avoid:
            carrot = avoid_robots(world, world.my_track(), carrot)
        linear, angular = self.steer(world.my_track(), carrot, max_speed)
        return linear, angular, {'mode': mode}

    def ball_play(self, world):
        """
        Summary: Plays the ball: where to steer and how fast.
        Input: world
        Output: (command, carrot, max_speed, mode): either a ready command
                (v, w, status) and the rest None (special situations,
                waiting at a penalty area), or command None and the carrot
                point, the speed limit and the mode name
        Additional info: 'along' < 0 means we are behind the ball (seen from
                         the goal), 'offset' is our distance from the push
                         line. The team-zone roles blend this carrot with
                         their support position (team_zones.py).
        """
        me = world.my_track()
        ball = self.ball_estimate(world)

        # a strategy may take over completely (e.g. run back)
        command = self.special_situation(world, me, ball)
        if command is not None:
            self.carrot = None
            self.push_memory = 0.0
            return command, None, None, None

        # ball in a penalty area: wait outside it
        for area in self.forbidden_areas:
            if area.contains(ball.x, ball.y):
                self.carrot = None
                self.push_memory = 0.0
                return self.wait(me, ball, area), None, None, None

        aim_x, aim_y = self.aim_point(world, ball)
        push_x, push_y = self.push_direction(ball, aim_x, aim_y)
        across_x, across_y = -push_y, push_x
        along = (me.x - ball.x) * push_x + (me.y - ball.y) * push_y
        offset = (me.x - ball.x) * across_x + (me.y - ball.y) * across_y

        behind = (ball.x - LEAN_BEHIND_DISTANCE * push_x, ball.y - LEAN_BEHIND_DISTANCE * push_y)
        through = (ball.x + LEAN_THROUGH_DISTANCE * push_x, ball.y + LEAN_THROUGH_DISTANCE * push_y)

        # 1. ball in the way to the behind point: pass it on our side
        gap = distance_point_to_segment(me.x, me.y, behind[0], behind[1], ball.x, ball.y)
        in_the_way = clamp((LEAN_AROUND_DISTANCE - gap) / (0.5 * LEAN_AROUND_DISTANCE), 0.0, 1.0)
        if along < 0.0 and abs(offset) < LEAN_LINE_WIDTH:
            in_the_way = 0.0            # already behind the ball
        if in_the_way > 0.0:
            if self.side == 0.0:
                self.side = 1.0 if offset >= 0.0 else -1.0
        elif along < -0.5 * LEAN_BEHIND_DISTANCE:
            self.side = 0.0
        pass_point = (ball.x + self.side * LEAN_AROUND_DISTANCE * across_x - 0.5 * LEAN_BEHIND_DISTANCE * push_x,
                      ball.y + self.side * LEAN_AROUND_DISTANCE * across_y - 0.5 * LEAN_BEHIND_DISTANCE * push_y)
        target = blend(behind, pass_point, in_the_way if self.side != 0.0 else 0.0)

        # 2. behind the ball and on the push line: carrot slides through the ball
        #    (once pushing, the line counts as wider: the ball always drifts
        #    a little, and that must not break off the push)
        line_width = LEAN_LINE_WIDTH * (1.0 + self.push_memory)
        is_behind = clamp((-along - 0.3 * LEAN_BEHIND_DISTANCE) / (0.5 * LEAN_BEHIND_DISTANCE), 0.0, 1.0)
        on_line = clamp(1.0 - abs(offset) / line_width, 0.0, 1.0)
        # push_boost: see ZoneShooter in team_zones.py (1.0 = no change)
        pushing = min(1.0, self.push_boost * is_behind * on_line)
        self.push_memory += LEAN_CARROT_SMOOTHING * (pushing - self.push_memory)
        target = blend(target, self.push_carrot(me, ball, push_x, push_y, through), pushing)
        target = self.field.clamp_inside(target[0], target[1], LEAN_WAIT_GAP)

        # 3. smooth the carrot over time (the ball position is noisy)
        if self.carrot is None:
            self.carrot = target
        else:
            self.carrot = blend(self.carrot, target, LEAN_CARROT_SMOOTHING)

        # 4. shot: pushing towards the goal close to the enemy penalty area:
        #    speed up (the ball has to roll into the goal on its own, we may
        #    not follow it into the area); grows smoothly with the alignment
        area = self.field.enemy_penalty_area
        heading_error = abs(wrap_angle(math.atan2(push_y, push_x) - me.heading))
        near_area = clamp((ball.x - (area.x_min - self.shot_zone)) / (0.5 * self.shot_zone), 0.0, 1.0)
        aimed = clamp(1.0 - heading_error / self.shot_angle, 0.0, 1.0)
        shooting = pushing * near_area * aimed

        # 5. steer: one law for everything
        max_speed = self.speed + pushing * (self.push_speed - self.speed)
        max_speed += shooting * (self.shot_speed - max_speed)
        if shooting > 0.5:
            mode = 'shoot'
        elif pushing > 0.5:
            mode = 'push'
        elif in_the_way > 0.5:
            mode = 'around'
        else:
            mode = 'behind'
        return None, self.carrot, max_speed, mode

    # ------------------------------------------------ hooks for the strategies
    def ball_estimate(self, world):
        """
        Summary: Which ball position the attacker plays with.
        Input: world
        Output: an object with x, y (the ball track by default)
        Additional info: strategies may predict the ball (see InterceptAttacker).
        """
        return world.ball

    def aim_point(self, world, ball):
        """
        Summary: Where the ball should go.
        Input: world, ball
        Output: (x, y)
        Additional info: default: the middle of the enemy goal.
        """
        return self.field.enemy_goal_center

    def special_situation(self, world, me, ball):
        """
        Summary: Lets a strategy take over completely in special situations.
        Input: world, our track, ball
        Output: (v, w, status) or None (= play normally)
        Additional info: default: never.
        """
        return None

    # ------------------------------------------------------------ the parts
    def push_direction(self, ball, aim_x, aim_y):
        """
        Summary: Direction the ball should be pushed in.
        Input: ball, aim point
        Output: unit vector (x, y)
        Additional info: towards the aim point; close to a wall (not in front
                         of a goal) it is turned AWAY from the wall towards the
                         middle, gradually from LEAN_WALL_DISTANCE on. Pushing
                         a ball along a wall only jams it.
        """
        push_x, push_y = unit_vector(aim_x - ball.x, aim_y - ball.y)
        distance, normal_x, normal_y = self.field.wall_distance(ball.x, ball.y)
        end_wall = abs(normal_x) > 0.99
        in_front_of_goal = end_wall and abs(ball.y) < self.field.goal_half_width + 0.1
        if not in_front_of_goal:
            closeness = clamp((LEAN_WALL_DISTANCE - distance) / (0.5 * LEAN_WALL_DISTANCE), 0.0, 1.0)
            push_x, push_y = unit_vector(push_x + 2.0 * closeness * normal_x, push_y + 2.0 * closeness * normal_y)
        return push_x, push_y

    @staticmethod
    def push_carrot(me, ball, push_x, push_y, through):
        """
        Summary: Carrot while pushing, with drift correction (over-steering).
        Input: our track, ball, push direction, the through point
        Output: (x, y)
        Additional info: a pushed round ball rolls along the line robot
                         centre -> ball, not where the robot is heading. Let e
                         be the angle between that line and the wanted
                         direction. The robot heads at
                           (direction to the ball) + LEAN_OVERSTEER * e.
                         LEAN_OVERSTEER = -0.5 (found in the offline tests:
                         -0.5 brought the ball to the enemy area in 21.5 s on
                         average, 0 in 30.5 s, +0.5 in 34 s) means: turn half
                         way from the ball line towards the wanted direction.
                         With the ball centred (e = 0) this is the through point.
        """
        ball_direction = math.atan2(ball.y - me.y, ball.x - me.x)
        wanted = math.atan2(push_y, push_x)
        error = wrap_angle(ball_direction - wanted)
        if abs(error) > LEAN_OVERSTEER_LIMIT:
            return through          # not really behind the ball: no correction
        heading = ball_direction + LEAN_OVERSTEER * error
        reach = math.hypot(through[0] - me.x, through[1] - me.y)
        return me.x + reach * math.cos(heading), me.y + reach * math.sin(heading)

    @staticmethod
    def steer(me, point, max_speed):
        """
        Summary: Smooth steering towards a point.
        Input: our track, the point, max_speed
        Output: (v, w)
        Additional info: alpha = heading error to the point;
                           w = LEAN_TURN_GAIN * alpha
                           v = max_speed * cos(alpha)^2   (0 when |alpha| > 90 deg)
                         The robot drives slower the more it has to turn, so it
                         drives arcs instead of stopping to turn on the spot.
                         Close to the point it slows down (no overshoot).
        """
        delta_x = point[0] - me.x
        delta_y = point[1] - me.y
        distance = math.hypot(delta_x, delta_y)
        alpha = wrap_angle(math.atan2(delta_y, delta_x) - me.heading)
        facing = max(0.0, math.cos(alpha))
        linear = max_speed * facing * facing * min(1.0, distance / 0.2)
        angular = LEAN_TURN_GAIN * alpha
        return linear, angular

    def wait(self, me, ball, area):
        """
        Summary: Waits in front of a penalty area the ball is in.
        Input: our track, ball, the area
        Output: (v, w, status)
        Additional info: the waiting point is LEAN_WAIT_GAP outside the area
                         edge that faces the field centre, at the ball's y.
        """
        if area.center_x > 0.0:
            target_x = area.x_min - LEAN_WAIT_GAP
        else:
            target_x = area.x_max + LEAN_WAIT_GAP
        target_y = clamp(ball.y, area.y_min, area.y_max)
        if math.hypot(target_x - me.x, target_y - me.y) < 0.1:
            linear, angular = turn_to(me, math.atan2(ball.y - me.y, ball.x - me.x))
        else:
            linear, angular = goto(me, target_x, target_y, max_speed=self.speed)
        return linear, angular, {'mode': 'wait'}


ROLES['L'] = LeanAttacker


# ============================================================ more strategies
class ShooterAttacker(LeanAttacker):
    """
    Summary: STRATEGY S: first bring the ball to a shooting spot in front of
             the enemy goal, then push it straight into the goal.
    Additional info: from the simulation attacker: a ball pushed from the
                     side towards the goal leaves at a bad angle; from the
                     shooting spot (straight in front of the goal) the push
                     goes straight in. Member to_goal (hysteresis).
    """
    name = 'S'

    def __init__(self, field, parameters=None):
        """
        Summary: Aiming at the spot first.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, parameters)
        self.to_goal = False

    def aim_point(self, world, ball):
        """
        Summary: Shooting spot until the ball is close to it, then the goal.
        Input: world, ball
        Output: (x, y)
        Additional info: the spot is LEAN_SPOT_GAP in front of the enemy
                         penalty area, in the middle. "Close" = within
                         LEAN_SPOT_RADIUS (and switch back only at twice that).
        """
        area = self.field.enemy_penalty_area
        spot_x, spot_y = area.x_min - LEAN_SPOT_GAP, area.center_y
        distance = math.hypot(ball.x - spot_x, ball.y - spot_y)
        if self.to_goal:
            self.to_goal = distance < 2.0 * LEAN_SPOT_RADIUS or ball.x > spot_x
        else:
            self.to_goal = distance < LEAN_SPOT_RADIUS or ball.x > spot_x
        if self.to_goal:
            return self.field.enemy_goal_center
        return spot_x, spot_y


class InterceptAttacker(LeanAttacker):
    """
    Summary: STRATEGY I: plays with the PREDICTED ball position.
    Additional info: when the ball rolls, the plain attacker drives to where
                     the ball WAS and arrives late. Here the ball position is
                     moved forward by its velocity for the time we need to
                     get there (at most LEAN_INTERCEPT_TIME).
    """
    name = 'I'

    def ball_estimate(self, world):
        """
        Summary: Ball position in t seconds, t = time we need to reach it.
        Input: world
        Output: an object with x, y
        Additional info: t = distance / our speed, capped; the point is kept
                         inside the field. Slow balls (< 0.1 m/s) are not moved.
        """
        ball = world.ball
        me = world.my_track()
        if math.hypot(ball.velocity_x, ball.velocity_y) < 0.1:
            return ball
        reach_time = min(LEAN_INTERCEPT_TIME, math.hypot(ball.x - me.x, ball.y - me.y) / self.speed)
        x, y = self.field.clamp_inside(ball.x + ball.velocity_x * reach_time,
                                       ball.y + ball.velocity_y * reach_time, 0.1)
        return _Point(x, y)


class RetreatAttacker(LeanAttacker):
    """
    Summary: STRATEGY R: like L, but when the enemy has the ball in our half,
             it runs back and stands between the ball and our goal.
    Additional info: from the simulation attacker (retreat). "Enemy has the
                     ball" = an enemy robot is closer to the ball than we are
                     and within LEAN_ENEMY_BALL_DISTANCE of it.
    """
    name = 'R'

    def special_situation(self, world, me, ball):
        """
        Summary: Runs back to the shadow point when the enemy attacks in our half.
        Input: world, our track, ball
        Output: (v, w, status) or None
        Additional info: shadow point: on the line ball -> our goal centre,
                         LEAN_SHADOW_DISTANCE from the ball, kept out of our
                         penalty area. There the robot faces the ball.
        """
        if ball.x > LEAN_RETREAT_LINE:
            return None
        our_distance = math.hypot(ball.x - me.x, ball.y - me.y)
        enemy_distances = [math.hypot(ball.x - enemy.x, ball.y - enemy.y)
                           for enemy in world.enemy_tracks() if enemy.valid]
        if not enemy_distances or min(enemy_distances) > min(our_distance, LEAN_ENEMY_BALL_DISTANCE):
            return None
        goal_x, goal_y = self.field.own_goal_center
        back_x, back_y = unit_vector(goal_x - ball.x, goal_y - ball.y)
        target_x = ball.x + LEAN_SHADOW_DISTANCE * back_x
        target_y = ball.y + LEAN_SHADOW_DISTANCE * back_y
        area = self.field.own_penalty_area
        target_x = max(target_x, area.x_max + LEAN_WAIT_GAP)
        target_x, target_y = self.field.clamp_inside(target_x, target_y, LEAN_WAIT_GAP)
        if math.hypot(target_x - me.x, target_y - me.y) < 0.1:
            linear, angular = turn_to(me, math.atan2(ball.y - me.y, ball.x - me.x))
        else:
            linear, angular = self.steer(me, (target_x, target_y), self.speed)
        return linear, angular, {'mode': 'retreat'}


class _Point:
    """
    Summary: A plain point with x, y (for a predicted ball).
    Additional info: -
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


ROLES['S'] = ShooterAttacker
ROLES['I'] = InterceptAttacker
ROLES['R'] = RetreatAttacker
