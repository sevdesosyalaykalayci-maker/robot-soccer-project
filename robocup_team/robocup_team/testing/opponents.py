"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: TEST TOOL, not part of our strategy. A more nuanced opponent to test our red
         team against (play it with blue: roles pro_A, pro_B, pro_C). pro_A striker:
         picks the side of the goal the keeper does not cover, steers the ball onto a
         straight shooting line, plays the ball sideways in a stand-off, waits for the
         clearance. pro_B goalkeeper: slides sideways along its line, predicts where a
         moving ball crosses it, covers the near post, clears to the side. pro_C
         defender: stands on the line goal -> ball outside its area, takes the ball in
         its own half when clearly closer than its striker, moves up when its team
         attacks.
"""
import math

from ..geom import (clamp, cross_product as cross, distance_point_to_segment as seg_point_dist,
                    dot_product as dot, sign, unit_vector as unit, wrap_angle as wrap)
from ..motion import goto, turn_to
from ..nav import plan_waypoint
from ..parameters import (BALL_RADIUS as R_BALL, MAX_ANGULAR_SPEED as W_MAX,
                          MAX_LINEAR_SPEED as V_MAX, ROBOT_BALL_CONTACT_DISTANCE as CONTACT,
                          ROBOT_RADIUS as R_ROBOT)
from ..roles import ROLES, Role


# ----------------------------------------------------------- extra controllers
def goto_pose_polar(tr, tx, ty, th_d, max_speed=V_MAX, gamma=2.0, k=4.0, h=1.2):
    """
    Summary: Lyapunov-based pose regulation of the unicycle (Spong, sec. 14.7.3; Aicardi et al.
             1995). With e the distance to the target, alpha the angle between the heading and
             the line to the target, and theta the angle between that line and the desired final
             heading: v = gamma * e * cos(alpha) w = k * alpha + gamma * cos(alpha) * sin(alpha)
             / alpha * (alpha + h * theta) V = 1/2 (e^2 + alpha^2 + h theta^2) decreases along
             the trajectories, so the robot reaches the point WITH the desired heading. v is
             saturated.
    Input: track, target point, wanted heading th_d, max_speed, gains gamma, k, h
    Output: (v, w)
    Additional info: -
    """
    dx, dy = tx - tr.x, ty - tr.y
    e = math.hypot(dx, dy)
    phi = math.atan2(dy, dx)
    alpha = wrap(phi - tr.heading)
    theta = wrap(phi - th_d)
    if e < 1e-3:
        return turn_to(tr, th_d)
    sinc = math.sin(alpha) / alpha if abs(alpha) > 1e-4 else 1.0
    v = clamp(gamma * e * math.cos(alpha), -max_speed, max_speed)
    w = k * alpha + gamma * math.cos(alpha) * sinc * (alpha + h * theta)
    return v, clamp(w, -W_MAX, W_MAX)


def follow_line_y(tr, x_line, y_t, max_speed=V_MAX, k_y=4.0, k_x=2.5, turn_gain=6.0):
    """
    Summary: Goalkeeper motion: the robot faces +y or -y and slides along the line x = x_line by
             driving forwards/backwards, steering slightly to cancel the error in x. Returns
             None when the robot is too far from the line or badly oriented, so the caller first
             drives onto the line.
    Input: track, line x_line, wanted y_t, max_speed, gains
    Output: (v, w), or None when the robot must first drive onto the line
    Additional info: -
    """
    psi = math.pi / 2 if wrap(tr.heading - math.pi / 2) ** 2 < wrap(tr.heading + math.pi / 2) ** 2 else -math.pi / 2
    e_x = x_line - tr.x
    if abs(wrap(tr.heading - psi)) > 0.6 or abs(e_x) > 0.15:
        return None
    f = math.sin(psi)                      # +1 when facing +y
    e_y = y_t - tr.y
    v = clamp(k_y * e_y * f, -max_speed, max_speed)
    s = 1.0 if v > 0.02 else -1.0 if v < -0.02 else 0.0
    th_d = psi - f * s * math.atan(k_x * e_x)
    w = clamp(turn_gain * wrap(th_d - tr.heading), -W_MAX, W_MAX)
    return v, w



# ------------------------------------------------------------- navigation
def apf_direction(world, px, py, wx, wy, d0=0.8, eta=0.06):
    """
    Summary: Artificial potential field (Khatib): the attractive pull towards the way-point plus
             the repulsive push of every robot closer than d0, F_rep = eta (1/d - 1/d0) / d^2 *
             (p - p_j)/d . Returns a unit direction.
    Input: world, robot position (px, py), way-point (wx, wy), range d0, gain eta
    Output: unit direction (x, y)
    Additional info: -
    """
    ax, ay = wx - px, wy - py
    n = math.hypot(ax, ay)
    if n < 1e-6:
        return 0.0, 0.0
    fx, fy = ax / n, ay / n
    for _, tr in world.other_robots():
        dx, dy = px - tr.x, py - tr.y
        d = math.hypot(dx, dy)
        if 1e-6 < d < d0:
            k = eta * (1.0 / d - 1.0 / d0) / (d * d)
            fx += k * dx / d
            fy += k * dy / d
    n = math.hypot(fx, fy)
    if n < 1e-6:
        return 0.0, 0.0
    return fx / n, fy / n


def nav_goto(world, zones, tx, ty, avoid_robots=True, **kw):
    """
    Summary: goto() through the first way-point of the path planned around the forbidden areas,
             deflected around the other robots by a potential field.
    Input: world, forbidden areas, target, avoid_robots, goto() options
    Output: (v, w)
    Additional info: -
    """
    me = world.my_track()
    wx, wy = plan_waypoint(world.field, zones, me.x, me.y, tx, ty)
    final = (wx, wy) == (tx, ty)
    if not final:
        kw = dict(kw)
        kw['slow_radius'] = 0.05
        kw['tolerance'] = 0.0
    if avoid_robots:
        dist = math.hypot(wx - me.x, wy - me.y)
        fx, fy = apf_direction(world, me.x, me.y, wx, wy)
        ax, ay = (wx - me.x) / max(dist, 1e-6), (wy - me.y) / max(dist, 1e-6)
        if dist > 0.15 and fx * ax + fy * ay < 0.995:
            look = min(dist, 0.4)
            return goto(me, me.x + fx * look, me.y + fy * look,
                        **dict(kw, slow_radius=0.05, tolerance=0.0))
    return goto(me, wx, wy, **kw)


# ------------------------------------------------------------------ skills
def predict_ball(world, horizon):
    """
    Summary: Ball position after `horizon` seconds, with the rolling resistance of the pitch
             modelled as v_dot = -v / tau (a ball kicked at 1 m/s rolls about 1.5 m in the
             simulator, hence tau = 1.5 s). Bounces are ignored, the point is kept inside the
             field.
    Input: world, horizon (s)
    Output: predicted ball position (x, y)
    Additional info: -
    """
    b = world.ball
    tau = 1.5
    k = tau * (1.0 - math.exp(-horizon / tau))
    x, y = b.x + b.velocity_x * k, b.y + b.velocity_y * k
    return world.field.clamp_inside(x, y, R_BALL)


def ball_crossing_y(world, x_line):
    """
    Summary: Where the moving ball crosses x = x_line, or None if it will not reach it.
    Input: world, line x_line
    Output: y where the ball crosses the line, or None
    Additional info: -
    """
    b = world.ball
    if b.velocity_x > -0.05 or b.x <= x_line:
        return None
    tau = 1.5
    reach = b.speed * tau                        # how far the ball can still roll
    dist_x = b.x - x_line
    if dist_x > reach * abs(b.velocity_x) / max(b.speed, 1e-6) + 0.1:
        return None
    return b.y + b.velocity_y * dist_x / -b.velocity_x


class AimSelector:
    """
    Summary: Picks the point of the goal that is least covered by the opponents. The candidate
             whose shot line has the largest clearance wins, with a small preference for the
             centre and for the previous choice (hysteresis).
    Input: -
    Output: -
    Additional info: members field, last (last chosen y), max_y
    """

    def __init__(self, field, max_y=0.35):
        """
        Summary: Stores the field and the largest aim y.
        Input: field, max_y
        Output: -
        Additional info: -
        """
        self.field = field
        self.last = 0.0
        self.max_y = max_y

    def __call__(self, world, bx, by):
        """
        Summary: Chooses the aim point on the enemy goal line.
        Input: world, ball position (bx, by)
        Output: ((x, y) of the aim, clearance of the shot line in m)
        Additional info: -
        """
        gx = self.field.half_length + 0.1
        hw = min(self.field.goal_half_width - R_BALL - 0.08, self.max_y)
        best, best_score, best_clear = 0.0, -1e9, 0.0
        for k in range(-2, 3):
            ay = hw * k / 2.0
            clear = 1.0
            for tr in world.enemy_tracks():
                d = seg_point_dist(bx, by, gx, ay, tr.x, tr.y) - R_ROBOT - R_BALL
                clear = min(clear, d)
            score = min(clear, 0.5) - 0.05 * abs(ay) + (0.12 if abs(ay - self.last) < 1e-6 else 0.0)
            if score > best_score:
                best, best_score, best_clear = ay, score, clear
        self.last = best
        return (gx, best), best_clear


def attack_direction(field, bx, by, y_goal, x_shot=1.45, k=1.6):
    """
    Summary: Direction in which to push the ball when attacking. A shot can only be taken from
             outside the opponent penalty area, and a ball pushed at full speed (0.72 m/s) rolls
             only about 1.1 m. The shortest way to the goal line is straight along +x from the
             middle of the front edge of the area, so the ball is first steered onto the line y
             = y_goal with the vector field dy/dx = k (y_goal - y) (the error decays by e every
             1/k m), and is shot straight at the goal once it is close (x > x_shot).
    Input: field, ball position, wanted goal y, x_shot, gain k
    Output: unit push direction (x, y)
    Additional info: -
    """
    if bx >= x_shot:
        return unit(field.half_length + 0.1 - bx, y_goal - by)
    ang = clamp(math.atan(k * (y_goal - by)), -math.radians(60), math.radians(60))
    return math.cos(ang), math.sin(ang)


def heads_into_own_goal(field, bx, by, ux, uy):
    """
    Summary: True if a ball pushed from (bx, by) along u runs towards our goal mouth.
    Input: field, ball position, push direction
    Output: True or False
    Additional info: -
    """
    if ux >= -0.05:
        return False
    t = (-field.half_length - bx) / ux
    if t > 3.0:
        return False
    y = by + uy * t
    return abs(y) < field.goal_half_width + 0.3


def push_direction(world, bx, by, ax, ay, zones, own_goal_check=True):
    """
    Summary: Direction u to push the ball from (bx, by) towards the aim (ax, ay). If the robot
             cannot stand behind the ball (a wall or a forbidden area is in the way), u is
             turned step by step until it can; None if no direction works.
    Input: world, ball, aim, forbidden areas, own_goal_check
    Output: unit push direction (x, y) or None
    Additional info: -
    """
    f = world.field
    u0 = math.atan2(ay - by, ax - bx)
    for k in (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6):
        a = u0 + k * math.radians(15.0)
        ux, uy = math.cos(a), math.sin(a)
        px, py = bx - ux * (CONTACT + 0.04), by - uy * (CONTACT + 0.04)
        if not f.inside(px, py, R_ROBOT + 0.02):
            continue
        ok = True
        for z in zones:
            if z.signed_distance(px, py)[0] < R_ROBOT + 0.05:
                ok = False
                break
        if not ok:
            continue
        if own_goal_check and heads_into_own_goal(f, bx, by, ux, uy):
            continue
        return ux, uy
    return None


def time_to_ball(world, tr, bx, by, ux, uy):
    """
    Summary: Rough time for robot `tr` to be behind the ball, ready to push along u. Shared with
             the teammates to decide who goes for the ball.
    Input: world, robot track, ball position, push direction
    Output: estimated time in s
    Additional info: -
    """
    px, py = bx - ux * CONTACT, by - uy * CONTACT
    d = math.hypot(px - tr.x, py - tr.y)
    rx, ry = tr.x - bx, tr.y - by
    along = -dot(rx, ry, ux, uy)
    t = d / V_MAX + abs(wrap(math.atan2(py - tr.y, px - tr.x) - tr.heading)) / 4.0
    if along < 0.05 * math.hypot(rx, ry):           # robot in front of the ball: orbit
        phi = abs(wrap(math.atan2(ry, rx) - math.atan2(-uy, -ux)))
        t += phi * (CONTACT + 0.12) / V_MAX
    return t


class BallPusher:
    """
    Summary: Gets behind the ball and pushes it along u. APPROACH: when the robot is on the
             wrong side of the ball it orbits it on a circle (way-points 45 degrees ahead on the
             circle) so that it never touches the ball from the wrong side. Once behind it, it
             drives to a staging point on the line behind the ball with the Lyapunov pose
             controller, so it arrives already facing along u. CHARGE: when aligned, it drives
             through the ball towards a point 0.35 m past it. Steering at that point (and not at
             the aim) corrects small lateral errors, the round front of the robot does the rest.
    Input: -
    Output: -
    Additional info: members mode, orbit_dir, u_lock, stand-off timers
    """

    def __init__(self, use_polar=True):
        """
        Summary: Starts in APPROACH mode.
        Input: use_polar (use the Lyapunov pose controller)
        Output: -
        Additional info: -
        """
        self.mode = 'approach'
        self.orbit_dir = 0.0
        self.use_polar = use_polar
        self.u_lock = None
        self.t_last = 0.0
        self.turn_rate = 0.8          # rad/s, how fast the push direction may turn in a charge
        self.max_turn = 0.7           # rad, larger changes need a new approach
        # stand-off handling
        self.blocked_since = None
        self.retreat_until = -1.0
        self.side_until = -1.0
        self.side_sign = 1.0
        self.patience = 1.0           # s, blocked this long -> retreat

    def reset(self):
        """
        Summary: Back to APPROACH mode.
        Input: -
        Output: -
        Additional info: -
        """
        self.mode = 'approach'
        self.orbit_dir = 0.0
        self.u_lock = None

    def standoff(self, world, bx, by, ux, uy):
        """
        Summary: Stand-off at the ball: robots of both teams stop near it because none may move
                 towards another. When we are kept still by the safety filter for `patience`
                 seconds, we back away from the ball (moving away is always allowed) and then
                 push the ball 65 degrees to the side away from the nearest opponent for 2 s.
                 Returns (u, command or None).
        Input: world, ball position, push direction
        Output: (push direction, command or None)
        Additional info: -
        """
        me, t = world.my_track(), world.time
        if t < self.retreat_until:
            e = wrap(math.atan2(by - me.y, bx - me.x) - me.heading)
            return (ux, uy), (-0.35, clamp(3.0 * e, -3.0, 3.0))
        near = math.hypot(bx - me.x, by - me.y) < CONTACT + 0.35
        if world.last_safety_reason in ('robot', 'freeze') and near and me.speed < 0.06:
            if self.blocked_since is None:
                self.blocked_since = t
            elif t - self.blocked_since > self.patience:
                opp = min(world.enemy_tracks(), key=lambda o: math.hypot(o.x - bx, o.y - by),
                          default=None)
                c = 0.0 if opp is None else cross(ux, uy, opp.x - bx, opp.y - by)
                self.side_sign = -1.0 if c > 0 else 1.0
                self.retreat_until = t + 0.7
                self.side_until = t + 2.7
                self.blocked_since = None
                self.mode = 'approach'
                self.u_lock = None
                # a little randomness breaks the symmetry between two careful teams
                self.patience = 0.8 + 0.6 * ((sum(map(ord, world.my_name)) + int(t * 10)) % 7) / 7.0
                return (ux, uy), (-0.35, 0.0)
        else:
            self.blocked_since = None
        if t < self.side_until:
            a = math.atan2(uy, ux) + self.side_sign * math.radians(65)
            return (math.cos(a), math.sin(a)), None
        return (ux, uy), None

    def step(self, world, bx, by, ux, uy, zones=(), v_charge=V_MAX):
        """
        Summary: One step of the ball skill: approach behind the ball, then charge through it.
        Input: world, ball position, push direction, forbidden areas, charge speed
        Output: (v, w)
        Additional info: -
        """
        me = world.my_track()
        f = world.field
        (ux, uy), cmd = self.standoff(world, bx, by, ux, uy)
        if cmd is not None:
            return cmd
        if self.mode == 'charge' and self.u_lock is not None:
            # during a charge the push direction may only turn slowly (the ball
            # has to stay on the round front of the robot); a big change of the
            # wanted direction ends the charge and the robot lines up again
            a_lock = math.atan2(self.u_lock[1], self.u_lock[0])
            diff = wrap(math.atan2(uy, ux) - a_lock)
            if abs(diff) > self.max_turn:
                self.mode = 'approach'
                self.u_lock = None
            else:
                dt = clamp(world.time - self.t_last, 0.0, 0.1)
                a_lock += clamp(diff, -self.turn_rate * dt, self.turn_rate * dt)
                self.u_lock = (math.cos(a_lock), math.sin(a_lock))
                ux, uy = self.u_lock
        self.t_last = world.time
        rx, ry = me.x - bx, me.y - by
        dist = math.hypot(rx, ry)
        along = -dot(rx, ry, ux, uy)              # > 0 when the robot is behind the ball
        lat = cross(ux, uy, rx, ry)               # signed lateral offset from the push line
        th_u = math.atan2(uy, ux)
        head_err = wrap(th_u - me.heading)

        if self.mode == 'charge':
            if (along < 0.6 * CONTACT or abs(lat) > 0.11 or dist > CONTACT + 0.25
                    or abs(head_err) > 0.9):
                self.mode = 'approach'
                self.u_lock = None
        if self.mode == 'approach':
            if (along > CONTACT - 0.04 and abs(lat) < 0.05 and abs(head_err) < 0.3
                    and dist < CONTACT + 0.2):
                self.mode = 'charge'
                self.u_lock = (ux, uy)

        if self.mode == 'charge':
            tx, ty = bx + ux * 0.35, by + uy * 0.35
            e = wrap(math.atan2(ty - me.y, tx - me.x) - me.heading)
            c = max(0.0, math.cos(e))
            return v_charge * c ** 4, clamp(6.0 * e, -W_MAX, W_MAX)

        # ---- approach
        if along > 0.08 and abs(lat) < along * 1.5 + 0.05:
            # behind the ball: staging point on the push line, further back when
            # the lateral error is large, so that the path curves in smoothly
            back = CONTACT + 0.03 + min(0.45, 1.3 * abs(lat))
            tx, ty = bx - ux * back, by - uy * back
            wx, wy = plan_waypoint(f, zones, me.x, me.y, tx, ty)
            if (wx, wy) != (tx, ty):
                return goto(me, wx, wy, slow_radius=0.05, tolerance=0.0)
            if self.use_polar:
                return goto_pose_polar(me, tx, ty, th_u)
            if math.hypot(tx - me.x, ty - me.y) < 0.04:
                return turn_to(me, th_u)
            return goto(me, tx, ty, slow_radius=0.15)

        # in front of / beside the ball: orbit around it
        r_orb = CONTACT + 0.12
        phi_r = math.atan2(ry, rx)
        delta = wrap(math.atan2(-uy, -ux) - phi_r)
        if self.orbit_dir == 0.0 or abs(delta) < 2.4:
            self.orbit_dir = 1.0 if delta >= 0 else -1.0
        for direction in (self.orbit_dir, -self.orbit_dir):
            step = direction * min(abs(delta) if direction * delta > 0 else 2 * math.pi - abs(delta),
                                   math.radians(50))
            wx = bx + r_orb * math.cos(phi_r + step)
            wy = by + r_orb * math.sin(phi_r + step)
            if f.inside(wx, wy, R_ROBOT + 0.01):
                self.orbit_dir = direction
                break
        return nav_goto(world, zones, wx, wy, slow_radius=0.05, turn_gain=6.0)


# ------------------------------------------------------------------- roles
def outside_zones(x, y, zones, clearance):
    """
    Summary: Pushes a point out of the forbidden areas until its distance to each is at least
             `clearance`.
    Input: point (x, y), forbidden areas, clearance
    Output: the moved point (x, y)
    Additional info: -
    """
    for _ in range(4):
        moved = False
        for z in zones:
            d, nx, ny = z.signed_distance(x, y)
            if d < clearance:
                x += (clearance - d) * nx
                y += (clearance - d) * ny
                moved = True
        if not moved:
            break
    return x, y


def hold_position(world, tx, ty, face_x, face_y, zones=(), tolerance=0.06, max_speed=V_MAX):
    """
    Summary: Drive to (tx, ty) (forwards or backwards, around the forbidden areas) and then face
             a point.
    Input: world, position, point to face, forbidden areas, tolerance, max_speed
    Output: (v, w)
    Additional info: -
    """
    me = world.my_track()
    if math.hypot(tx - me.x, ty - me.y) > tolerance:
        return nav_goto(world, zones, tx, ty, max_speed=max_speed, reverse_allowed=True, slow_radius=0.3)
    return turn_to(me, math.atan2(face_y - me.y, face_x - me.x))


class ProStriker(Role):
    """
    Summary: Test opponent striker: aims at the open side of the goal, steers the ball onto a
             straight shooting line, plays the ball sideways in a stand-off, waits for the
             clearance when the ball is in the other area.
    Input: -
    Output: -
    Additional info: not part of our strategy
    """
    name = 'pro_A'

    def __init__(self, field, params=None):
        """
        Summary: Creates the ball skill and the aim selector.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, params)
        self.pusher = BallPusher(use_polar=self.parameters.get('use_polar', False))
        self.aim = AimSelector(field)

    def step(self, world):
        """
        Summary: One decision of the test striker.
        Input: world
        Output: (v, w, status)
        Additional info: -
        """
        f = self.field
        me, b = world.my_track(), world.ball
        dist = math.hypot(b.x - me.x, b.y - me.y)
        bx, by = predict_ball(world, min(0.8, 0.5 * dist / V_MAX))
        status = {'claim': False, 'cost': 99.0, 'mode': ''}

        # ball in our penalty area: it belongs to the goalkeeper
        if f.own_penalty_area.contains(bx, by, 0.05):
            side = sign(by) if abs(by) > 0.2 else 1.0
            tx, ty = outside_zones(-1.4, 1.35 * side, self.forbidden_areas, R_ROBOT + 0.12)
            status['mode'] = 'wait_clear'
            self.pusher.reset()
            v, w = hold_position(world, tx, ty, bx, by, self.forbidden_areas)
            return v, w, status

        aim, _ = self.aim(world, bx, by)
        ux, uy = attack_direction(f, bx, by, aim[1])
        u = push_direction(world, bx, by, bx + ux, by + uy, self.forbidden_areas)
        if self.pusher.mode == 'charge' and self.pusher.u_lock is not None:
            # a charge is not interrupted when the ball enters the opponent area:
            # the safety filter stops us at its edge and the ball rolls on
            ud = u if u is not None else attack_direction(f, b.x, b.y, aim[1])
            v, w = self.pusher.step(world, b.x, b.y, *ud, zones=self.forbidden_areas)
            if self.pusher.mode == 'charge':
                status.update(claim=True, cost=0.0, mode='attack:charge')
                return v, w, status
        if u is None:
            # The ball is in (or right at) the opponent area and only their
            # goalkeeper may touch it. Wait just outside the area on the line from
            # their goal through the ball: a clearance comes straight to us while
            # their goalkeeper is away from its line.
            if self.parameters.get('lurk', 'clearance') == 'clearance':
                gx, gy = f.enemy_goal_center
                dx, dy = unit(bx - gx, by - gy)
            else:
                dx, dy = -1.0, 0.0
            tx, ty = outside_zones(bx + 0.3 * dx, by + 0.3 * dy, self.forbidden_areas, R_ROBOT + 0.06)
            status['mode'] = 'lurk'
            self.pusher.reset()
            v, w = hold_position(world, tx, ty, bx, by, self.forbidden_areas)
            return v, w, status

        status['cost'] = time_to_ball(world, me, bx, by, *u)
        status['claim'] = True
        sidestep = world.time < self.pusher.side_until
        status['mode'] = ('side:' if sidestep else 'attack:') + self.pusher.mode
        v, w = self.pusher.step(world, bx, by, *u, zones=self.forbidden_areas)
        return v, w, status


class ProGoalkeeper(Role):
    """
    Summary: Test opponent keeper: slides sideways along its line, predicts where a moving ball
             crosses it, covers the near post, clears balls from its area to the side.
    Input: -
    Output: -
    Additional info: not part of our strategy
    """
    name = 'pro_B'

    def __init__(self, field, params=None):
        """
        Summary: Computes the keeper line and creates the ball skill.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, params)
        self.forbidden_areas = [field.enemy_penalty_area]                 # the only area it may not enter
        self.x_line = -field.half_length + self.parameters.get('goal_line_offset', 0.27)
        self.y_lim = field.goal_half_width - 0.12
        self.pusher = BallPusher(use_polar=self.parameters.get('use_polar', False))
        self.clearing = False

    def step(self, world):
        """
        Summary: One decision of the test keeper.
        Input: world
        Output: (v, w, status)
        Additional info: -
        """
        f = self.field
        me, b = world.my_track(), world.ball
        status = {'claim': False, 'cost': 99.0, 'mode': ''}

        in_box = f.own_penalty_area.contains(b.x, b.y, 0.0 if not self.clearing else 0.15)
        slow = b.speed < 0.6 or b.velocity_x > 0.0
        behind_me = b.x < me.x - 0.05 and abs(b.y) < f.goal_half_width + 0.1
        if in_box and slow and b.x > -f.half_length + 0.08 and not (behind_me and abs(b.y - me.y) < CONTACT):
            # clear towards the wing on the side of the ball, away from the goal
            side = sign(b.y) if abs(b.y) > 0.15 else (1.0 if me.y <= b.y else -1.0)
            u = push_direction(world, b.x, b.y, -1.0, 2.2 * side, self.forbidden_areas)
            if u is not None:
                self.clearing = True
                status.update(claim=True, mode='clear:' + self.pusher.mode)
                v, w = self.pusher.step(world, b.x, b.y, *u, zones=self.forbidden_areas)
                return v, w, status
        self.clearing = False
        self.pusher.reset()

        # block: stand where the ball will cross our line, or on the line from a
        # point behind the goal centre to the ball (covers both posts)
        yc = ball_crossing_y(world, self.x_line)
        if yc is not None and abs(yc) < f.goal_half_width + 0.4:
            y_t = yc
            status['mode'] = 'save'
        else:
            y_t = b.y * (self.x_line + f.half_length + 0.6) / max(b.x + f.half_length + 0.6, 0.3)
            status['mode'] = 'guard'
        y_t = clamp(y_t, -self.y_lim, self.y_lim)
        x_line = self.x_line
        if b.x < -f.half_length + 0.75 and abs(b.y) > f.goal_half_width - 0.05:
            # ball wide and close to our goal line: close the near post, a ball
            # rolling along the goal line must not pass behind the keeper
            x_line = -f.half_length + R_ROBOT + 0.035
            y_t = sign(b.y) * (f.goal_half_width - R_ROBOT + 0.06)
            status['mode'] = 'post'

        cmd = follow_line_y(me, x_line, y_t)
        if cmd is None:
            if math.hypot(x_line - me.x, y_t - me.y) > 0.05:
                v, w = goto(me, x_line, y_t, reverse_allowed=True, slow_radius=0.2)
            else:
                psi = math.pi / 2 if abs(wrap(me.heading - math.pi / 2)) < math.pi / 2 else -math.pi / 2
                v, w = turn_to(me, psi)
        else:
            v, w = cmd
        return v, w, status


class ProDefender(Role):
    """
    Summary: Test opponent defender: stands between ball and goal, takes the ball in its own
             half when it is clearly closer than its striker, moves up when its team attacks.
    Input: -
    Output: -
    Additional info: not part of our strategy
    """
    name = 'pro_C'

    def __init__(self, field, params=None):
        """
        Summary: Creates the ball skill and the aim selector.
        Input: field, parameters
        Output: -
        Additional info: -
        """
        super().__init__(field, params)
        self.pusher = BallPusher(use_polar=self.parameters.get('use_polar', False))
        self.aim = AimSelector(field)
        self.engaged = False

    def striker_cost(self, world, bx, by, ux, uy):
        # no message from the striker: estimate it from the poses of the
        # teammates that are outside our penalty area
        """
        Summary: Estimated time of the teammates (outside the own area) to be behind the ball.
        Input: world, ball position, push direction
        Output: time in s
        Additional info: -
        """
        best = 99.0
        for n in world.teammate_names:
            tr = world.robots[n]
            if tr.valid and not self.field.own_penalty_area.contains(tr.x, tr.y, R_ROBOT):
                best = min(best, time_to_ball(world, tr, bx, by, ux, uy))
        return best

    def step(self, world):
        """
        Summary: One decision of the test defender.
        Input: world
        Output: (v, w, status)
        Additional info: -
        """
        f = self.field
        me, b = world.my_track(), world.ball
        dist = math.hypot(b.x - me.x, b.y - me.y)
        bx, by = predict_ball(world, min(0.8, 0.5 * dist / V_MAX))
        status = {'claim': False, 'cost': 99.0, 'mode': ''}
        lead = world.our_score - world.enemy_score
        late = world.match_time() > 240.0

        ball_in_box = f.own_penalty_area.contains(bx, by, 0.08)
        # in our own half, push the ball to the wing, not across our goal
        if bx < -1.0:
            aim = (0.8, clamp(by * 3.0, -1.9, 1.9) if abs(by) > 0.2 else 1.9 * (-1 if me.y > by else 1))
        else:
            aim, _ = self.aim(world, bx, by)
        u = push_direction(world, bx, by, aim[0], aim[1], self.forbidden_areas)
        if u is not None and not ball_in_box:
            my_cost = time_to_ball(world, me, bx, by, *u)
            status['cost'] = my_cost
            a_cost = self.striker_cost(world, bx, by, *u)
            half = 0.0 if not (late and lead < 0) else 0.8      # chasing a goal late: engage higher
            if not self.engaged and bx < half and my_cost + 0.3 < a_cost:
                self.engaged = True
            elif self.engaged and (bx > half + 0.5 or my_cost > a_cost + 0.5):
                self.engaged = False
        else:
            self.engaged = False

        if self.engaged:
            status.update(claim=True, mode='engage:' + self.pusher.mode)
            v, w = self.pusher.step(world, bx, by, *u, zones=self.forbidden_areas)
            return v, w, status
        self.pusher.reset()

        # shadow: on the line from our goal centre to the ball, outside our area
        gx, gy = f.own_goal_center
        ux, uy = unit(bx - gx, by - gy)
        dgb = math.hypot(bx - gx, by - gy)
        if f.enemy_penalty_area.contains(bx, by, 0.05) and not (late and lead > 0):
            # the ball is with their goalkeeper: cover the other side of the
            # area for a clearance, the striker covers the side of the ball
            side = -sign(by) if abs(by) > 0.15 else (1.0 if me.y >= 0 else -1.0)
            tx, ty = 1.2, 0.8 * side
            status['mode'] = 'press'
        elif bx > 0.0 and not (late and lead > 0):
            # we are attacking: second line behind the striker, collects rebounds
            push_up = 0.5 if (late and lead < 0) else 0.0
            tx = clamp(bx - 1.6 + push_up, -1.6, -0.3 + push_up)
            ty = clamp(0.5 * by, -1.2, 1.2)
            status['mode'] = 'support'
        else:
            s = clamp(0.5 * dgb, 1.35, 2.4)
            tx, ty = gx + ux * s, gy + uy * s
            status['mode'] = 'shadow'
        tx, ty = outside_zones(tx, ty, self.forbidden_areas, R_ROBOT + 0.08)
        tx, ty = f.clamp_inside(tx, ty, R_ROBOT + 0.05)
        v, w = hold_position(world, tx, ty, bx, by, self.forbidden_areas)
        return v, w, status


TEST_ROLES = {'pro_A': ProStriker, 'pro_B': ProGoalkeeper, 'pro_C': ProDefender}
ROLES.update(TEST_ROLES)       # makes the test roles available to Player
