"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: TEST TOOL, not part of our strategy. Offline 2-D simulator to test the
         strategy without Gazebo. It approximates the Gazebo world: robots are
         unicycles driven by wheel speeds (first-order lag, 20 rad/s limit); the ball
         rolls with v_dot = -v / 1.5 s, bounces on the walls and gets an impulse from
         the round front of the robots; a referee counts goals and resets after a goal;
         fouls are counted (collision blamed on every robot moving towards the other,
         entering the enemy area, a second robot in the own area) and with --enforce
         punished by a 30 s removal. Usage: python3 -m robocup_team.testing.sim2d
         --blue pro_B,pro_A,pro_C --video match.mp4
"""
import argparse
import math
import random

from ..field import Field, TeamFrame
from ..geom import clamp, wrap_angle as wrap
from ..parameters import (BALL_RADIUS as R_BALL, MAX_WHEEL_SPEED as MAX_WHEEL,
                          ROBOT_BALL_CONTACT_DISTANCE as CONTACT, ROBOT_RADIUS as R_ROBOT,
                          WHEEL_RADIUS as WHEEL_R, WHEEL_SEPARATION as WHEEL_SEP)
from ..player import Player
from . import opponents  # noqa: F401  (registers the test roles pro_A, pro_B, pro_C)

RED = ['red_1', 'red_2', 'red_3']
BLUE = ['blue_1', 'blue_2', 'blue_3']
START = {'red_1': (-1.8, 0.7, 0.0), 'red_2': (-1.8, 0.0, 0.0), 'red_3': (-1.8, -0.7, 0.0),
         'blue_1': (1.8, -0.7, math.pi), 'blue_2': (1.8, 0.0, math.pi), 'blue_3': (1.8, 0.7, math.pi)}


class Body:
    """
    Summary: One simulated robot.
    Input: -
    Output: -
    Additional info: members name, pose (x, y, th), wheel speeds (actual wl, wr and commanded
                     cl, cr), v, w, removed_until
    """
    def __init__(self, name, x, y, th):
        """
        Summary: A robot standing still at a pose.
        Input: name, x, y, th
        Output: -
        Additional info: -
        """
        self.name = name
        self.x, self.y, self.th = x, y, th
        self.wl = self.wr = 0.0          # actual wheel speeds
        self.cl = self.cr = 0.0          # commanded
        self.v = self.w = 0.0
        self.removed_until = -1.0

    @property
    def vx(self):
        """
        Summary: x component of the robot velocity.
        Input: -
        Output: m/s
        Additional info: -
        """
        return self.v * math.cos(self.th)

    @property
    def vy(self):
        """
        Summary: y component of the robot velocity.
        Input: -
        Output: m/s
        Additional info: -
        """
        return self.v * math.sin(self.th)


class RandomWalker:
    """
    Summary: Port of src/random_walk.cpp, for one robot.
    Input: -
    Output: -
    Additional info: members rng, limits, current wheel command, remaining time
    """

    def __init__(self, rng, max_linear=0.45, max_angular=1.8):
        """
        Summary: Stores the random generator and the speed limits.
        Input: rng, max_linear, max_angular
        Output: -
        Additional info: -
        """
        self.rng = rng
        self.ml, self.ma = max_linear, max_angular
        self.left = self.right = 0.0
        self.remaining = 0.0

    def __call__(self, dt):
        """
        Summary: Returns the wheel command; picks a new random motion when the old one has run
                 out.
        Input: dt (s)
        Output: (left, right) wheel speeds in rad/s
        Additional info: -
        """
        self.remaining -= dt
        if self.remaining <= 0:
            d = self.rng.random()
            if d < 0.2:
                v, w = 0.0, self.rng.uniform(-self.ma, self.ma)
            elif d < 0.35:
                v, w = -self.rng.uniform(0.1, 0.5 * self.ml), self.rng.uniform(-0.5, 0.5) * self.ma
            else:
                v, w = self.rng.uniform(0.1, self.ml), self.rng.uniform(-1, 1) * self.ma
            l = (v - w * WHEEL_SEP / 2) / WHEEL_R
            r = (v + w * WHEEL_SEP / 2) / WHEEL_R
            pk = max(abs(l), abs(r))
            if pk > MAX_WHEEL:
                l, r = l * MAX_WHEEL / pk, r * MAX_WHEEL / pk
            self.left, self.right = l, r
            self.remaining = self.rng.uniform(0.8, 2.5)
        return self.left, self.right


class Match:

    """
    Summary: A whole match in the 2-D simulator: physics, referee, foul counting and the players
             of both teams.
    Input: -
    Output: -
    Additional info: members bodies, ball state, score, fouls, controllers, log, frames
    """
    def __init__(self, red_roles, blue_roles, seed=0, restitution=0.3, enforce=False,
                 noise=0.002, params=None, record_every=0, pose_delay=0.0, command_delay=0.0):
        """
        Summary: Sets up the robots, the ball and the players.
        Input: roles of red and blue, seed, ball restitution, enforce (30 s removal), pose
               noise, parameters, record_every (frames), pose_delay and
               command_delay (s, to imitate the real robots: the camera pose
               arrives late, and the robot reacts late to a command)
        Output: -
        Additional info: -
        """
        self.rng = random.Random(seed)
        self.field = Field()          # team frame == world frame for red
        self.e = restitution
        self.empty_areas = False      # True: rule change, no robot may be in a penalty area
        self.enforce = enforce
        self.noise = noise
        self.dt_ctrl = 0.02
        self.n_sub = 4
        self.dt = self.dt_ctrl / self.n_sub
        self.pose_delay_steps = int(round(pose_delay / self.dt_ctrl))
        self.command_delay_steps = int(round(command_delay / self.dt_ctrl))
        self.snapshots = []
        self.command_queues = {}
        self.t = 0.0
        self.bodies = {n: Body(n, *START[n]) for n in RED + BLUE}
        self.bx = self.by = self.bvx = self.bvy = 0.0
        self.score = [0, 0]
        self.goal_time = None
        self.conceding = None
        self.fouls = {n: {'collision': 0, 'hard_collision': 0, 'opp_box': 0, 'own_box': 0}
                      for n in self.bodies}
        self.contacts = set()
        self.in_opp_box = {n: False for n in self.bodies}
        self.in_own_box = {n: False for n in self.bodies}
        self.controllers = {}
        for team, names, roles in (('red', RED, red_roles), ('blue', BLUE, blue_roles)):
            others = BLUE if team == 'red' else RED
            for n, r in zip(names, roles):
                if r == 'random':
                    self.controllers[n] = RandomWalker(self.rng)
                else:
                    self.controllers[n] = Player(self.field, team, n,
                                                 [m for m in names if m != n], others, r, params)
        self.record_every = record_every
        self.frames = []
        self.log = []

    # ---------------------------------------------------------------- physics
    def wall_push(self, x, y, r):
        """
        Summary: Pushes a disc back inside the field.
        Input: centre (x, y), radius r
        Output: (x, y, normal_x, normal_y, touched)
        Additional info: -
        """
        d, nx, ny = self.field.wall_distance(x, y)
        if d < r:
            x += (r - d) * nx
            y += (r - d) * ny
            return x, y, nx, ny, True
        return x, y, 0.0, 0.0, False

    def ball_walls(self):
        """
        Summary: Bounces the ball off the walls; lets it into the goal openings.
        Input: -
        Output: -
        Additional info: -
        """
        hl, gw = self.field.half_length, self.field.goal_half_width
        x, y = self.bx, self.by
        in_mouth = abs(y) < gw - R_BALL * 0.2
        if abs(x) > hl - R_BALL and in_mouth:
            # inside the goal opening / box: side walls of the box and the back
            back = hl + 0.445
            if abs(x) > back - R_BALL:
                x = math.copysign(back - R_BALL, x)
                self.bvx = -0.3 * self.bvx
            if abs(y) > gw - R_BALL and abs(x) > hl:
                y = math.copysign(gw - R_BALL, y)
                self.bvy = -0.3 * self.bvy
            self.bx, self.by = x, y
            return
        d, nx, ny = self.field.wall_distance(x, y)
        if d < R_BALL:
            self.bx, self.by = x + (R_BALL - d) * nx, y + (R_BALL - d) * ny
            vn = self.bvx * nx + self.bvy * ny
            if vn < 0:
                self.bvx -= (1 + 0.5) * vn * nx
                self.bvy -= (1 + 0.5) * vn * ny

    def active(self, b):
        """
        Summary: Is a robot on the field (not removed for a foul)?
        Input: body
        Output: True or False
        Additional info: -
        """
        return b.removed_until < self.t

    def physics_step(self):
        """
        Summary: One physics step: wheels, robot motion, robot-robot and robot-ball contacts,
                 rolling ball.
        Input: -
        Output: -
        Additional info: the ball rolls with v_dot = -v / 1.5 s
        """
        dt = self.dt
        lag = 1.0 - math.exp(-dt / 0.03)
        for b in self.bodies.values():
            if not self.active(b):
                continue
            b.wl += lag * (clamp(b.cl, -MAX_WHEEL, MAX_WHEEL) - b.wl)
            b.wr += lag * (clamp(b.cr, -MAX_WHEEL, MAX_WHEEL) - b.wr)
            b.v = WHEEL_R * (b.wl + b.wr) / 2
            b.w = WHEEL_R * (b.wr - b.wl) / WHEEL_SEP
            b.x += b.v * math.cos(b.th) * dt
            b.y += b.v * math.sin(b.th) * dt
            b.th = wrap(b.th + b.w * dt)
            b.x, b.y, _, _, _ = self.wall_push(b.x, b.y, R_ROBOT)
        # robot-robot
        names = [n for n, b in self.bodies.items() if self.active(b)]
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, c = self.bodies[names[i]], self.bodies[names[j]]
                dx, dy = c.x - a.x, c.y - a.y
                d = math.hypot(dx, dy)
                if d < 2 * R_ROBOT and d > 1e-9:
                    o = 0.5 * (2 * R_ROBOT - d)
                    a.x -= o * dx / d; a.y -= o * dy / d
                    c.x += o * dx / d; c.y += o * dy / d
        # ball
        decay = math.exp(-dt / 1.5)
        self.bvx *= decay
        self.bvy *= decay
        self.bx += self.bvx * dt
        self.by += self.bvy * dt
        for b in self.bodies.values():
            if not self.active(b):
                continue
            dx, dy = self.bx - b.x, self.by - b.y
            d = math.hypot(dx, dy)
            if d < CONTACT and d > 1e-9:
                nx, ny = dx / d, dy / d
                # velocity of the robot surface at the contact point
                ux = b.vx - b.w * R_ROBOT * ny
                uy = b.vy + b.w * R_ROBOT * nx
                un = ux * nx + uy * ny
                vn = self.bvx * nx + self.bvy * ny
                if vn < un:
                    vn_new = un + self.e * (un - vn)
                    self.bvx += (vn_new - vn) * nx
                    self.bvy += (vn_new - vn) * ny
                # a little friction along the surface
                ut, vt = -ux * ny + uy * nx, -self.bvx * ny + self.bvy * nx
                dvt = 0.1 * (ut - vt)
                self.bvx += -dvt * ny
                self.bvy += dvt * nx
                self.bx, self.by = b.x + nx * CONTACT, b.y + ny * CONTACT
        self.ball_walls()
        self.t += dt

    # ---------------------------------------------------------------- referee
    def reset_positions(self):
        """
        Summary: Referee reset after a goal: start poses, ball in front of the conceding team.
        Input: -
        Output: -
        Additional info: -
        """
        for n, b in self.bodies.items():
            if self.active(b):
                b.x, b.y, b.th = START[n]
            b.wl = b.wr = b.cl = b.cr = 0.0
        tf = TeamFrame(self.conceding)
        self.bx, self.by = tf.point_to_world(*self.field.ball_after_conceding)
        self.bvx = self.bvy = 0.0
        for c in self.controllers.values():
            if isinstance(c, Player):
                c.driver.reset()
                c.role.__init__(c.role.field, c.role.parameters)    # roles start fresh after a goal

    def referee(self):
        """
        Summary: Detects goals and resets the robots 1 s later.
        Input: -
        Output: -
        Additional info: -
        """
        hl, gw = self.field.half_length, self.field.goal_half_width
        if self.goal_time is None:
            if abs(self.by) < gw and self.bx < -hl - R_BALL:
                self.score[1] += 1; self.conceding = 'red'; self.goal_time = self.t
            elif abs(self.by) < gw and self.bx > hl + R_BALL:
                self.score[0] += 1; self.conceding = 'blue'; self.goal_time = self.t
            if self.goal_time is not None:
                self.log.append((round(self.t, 1), 'goal', list(self.score)))
        elif self.t - self.goal_time > 1.0:
            self.goal_time = None
            self.reset_positions()

    def check_fouls(self):
        """
        Summary: Counts fouls: entering the enemy area, a second robot in the own area,
                 collisions (blamed on every robot moving towards the other).
        Input: -
        Output: -
        Additional info: -
        """
        f = self.field
        for team, names in (('red', RED), ('blue', BLUE)):
            tf = TeamFrame(team)
            inside = []
            for n in names:
                b = self.bodies[n]
                if not self.active(b):
                    continue
                x, y = tf.point_to_team(b.x, b.y)
                in_opp = f.enemy_penalty_area.signed_distance(x, y)[0] < R_ROBOT
                if in_opp and not self.in_opp_box[n]:
                    self.foul(n, 'opp_box')
                self.in_opp_box[n] = in_opp
                in_own = f.own_penalty_area.signed_distance(x, y)[0] < R_ROBOT
                if in_own:
                    inside.append(n)
                if in_own and not self.in_own_box[n]:
                    # this robot just entered: a foul if a teammate is already inside
                    # (or any robot at all, if the areas must stay empty)
                    if self.empty_areas or any(self.in_own_box[m] for m in names if m != n):
                        self.foul(n, 'own_box')
                self.in_own_box[n] = in_own
        names = [n for n, b in self.bodies.items() if self.active(b)]
        now = set()
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, c = self.bodies[names[i]], self.bodies[names[j]]
                dx, dy = c.x - a.x, c.y - a.y
                d = math.hypot(dx, dy)
                if d < 2 * R_ROBOT + 0.004:
                    key = (names[i], names[j])
                    now.add(key)
                    if key in self.contacts:
                        continue
                    nx, ny = dx / d, dy / d
                    for who, sgn in ((a, 1.0), (c, -1.0)):
                        app = sgn * (who.vx * nx + who.vy * ny)
                        if app > 0.03:
                            self.foul(who.name, 'collision')
                            if app > 0.15:
                                self.foul(who.name, 'hard_collision')
        self.contacts = now

    def foul(self, n, kind):
        """
        Summary: Records a foul; with enforce, removes the robot for 30 s.
        Input: robot name, kind
        Output: -
        Additional info: -
        """
        self.fouls[n][kind] += 1
        self.log.append((round(self.t, 1), 'foul', n, kind))
        if self.enforce and kind in ('collision', 'opp_box', 'own_box'):
            b = self.bodies[n]
            b.removed_until = self.t + 30.0
            b.x, b.y = 20.0 + len(self.log), 20.0
            b.cl = b.cr = 0.0

    def return_removed(self):
        """
        Summary: Puts removed robots back in a corner after 30 s.
        Input: -
        Output: -
        Additional info: -
        """
        for n, b in self.bodies.items():
            if b.removed_until > 0 and self.t >= b.removed_until and b.x > 10:
                team = 'red' if n in RED else 'blue'
                tf = TeamFrame(team)
                x, y = tf.point_to_world(-2.4, -2.0 if n.endswith('3') else 2.0)
                b.x, b.y, b.th = x, y, (0.0 if team == 'red' else math.pi)
                b.removed_until = -1.0

    # ------------------------------------------------------------------- run
    def control_step(self):
        """
        Summary: One control step of all players (poses with noise in, wheel commands out).
        Input: -
        Output: -
        Additional info: -
        """
        t = self.t
        snapshot = []
        for n, b in self.bodies.items():
            nz = self.noise
            snapshot.append((n, b.x + self.rng.gauss(0, nz), b.y + self.rng.gauss(0, nz),
                             b.th + self.rng.gauss(0, nz)))
        snapshot.append(('ball', self.bx + self.rng.gauss(0, self.noise),
                         self.by + self.rng.gauss(0, self.noise), 0.0))
        # camera delay: the players get the snapshot of pose_delay ago
        self.snapshots.append(snapshot)
        if len(self.snapshots) > self.pose_delay_steps + 1:
            self.snapshots.pop(0)
        snapshot = self.snapshots[0]
        for n, c in self.controllers.items():
            b = self.bodies[n]
            if isinstance(c, RandomWalker):
                b.cl, b.cr = c(self.dt_ctrl)
                continue
            for s in snapshot:
                c.on_pose(s[0], s[1], s[2], s[3], t)
            c.on_score(*self.score)
            wheels, _ = c.tick(t, self.dt_ctrl)
            # robot reaction delay: the wheels follow the command of command_delay ago
            queue = self.command_queues.setdefault(n, [])
            queue.append(wheels)
            if len(queue) > self.command_delay_steps + 1:
                queue.pop(0)
            b.cl, b.cr = queue[0]

    def record(self):
        """
        Summary: Stores a frame for the video.
        Input: -
        Output: -
        Additional info: -
        """
        modes = {}
        for n, c in self.controllers.items():
            if isinstance(c, Player):
                modes[n] = c.last_status.get('mode', '')
        self.frames.append({
            't': self.t, 'ball': (self.bx, self.by), 'score': tuple(self.score),
            'robots': {n: (b.x, b.y, b.th, self.active(b)) for n, b in self.bodies.items()},
            'modes': modes})

    def run(self, duration=300.0):
        """
        Summary: Runs the match.
        Input: duration (s)
        Output: the Match itself
        Additional info: -
        """
        k = 0
        while self.t < duration:
            if self.goal_time is None:
                self.control_step()
            else:
                for b in self.bodies.values():
                    b.cl = b.cr = 0.0
            for _ in range(self.n_sub):
                self.physics_step()
            self.check_fouls()
            self.referee()
            self.return_removed()
            if self.record_every and k % self.record_every == 0:
                self.record()
            k += 1
        return self

    def summary(self):
        """
        Summary: Score and fouls of both teams.
        Input: -
        Output: dict
        Additional info: -
        """
        tot = {'red': {}, 'blue': {}}
        for n, fd in self.fouls.items():
            team = 'red' if n in RED else 'blue'
            for k, v in fd.items():
                tot[team][k] = tot[team].get(k, 0) + v
        return {'score': tuple(self.score), 'fouls': tot}


def main():
    """
    Summary: Command line entry: plays a match and prints the score, the fouls and the events.
    Input: command line arguments
    Output: -
    Additional info: -
    """
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--red', default='B,A,C', help='roles of red_1,red_2,red_3')
    ap.add_argument('--blue', default='random,random,random',
                    help='roles of blue_1..3: A,B,C,pro_A,pro_B,pro_C,chaser,random,idle')
    ap.add_argument('--time', type=float, default=300.0)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--restitution', type=float, default=0.3)
    ap.add_argument('--enforce', action='store_true', help='remove fouling robots for 30 s')
    ap.add_argument('--video', default='', help='write an mp4 of the match (needs cairo, ffmpeg)')
    a = ap.parse_args()
    m = Match(a.red.split(','), a.blue.split(','), seed=a.seed, restitution=a.restitution,
              enforce=a.enforce, record_every=5 if a.video else 0)
    m.run(a.time)
    print(m.summary())
    for e in m.log:
        print(e)
    if a.video:
        from .render import render_video
        render_video(m.frames, a.video)


if __name__ == '__main__':
    main()
