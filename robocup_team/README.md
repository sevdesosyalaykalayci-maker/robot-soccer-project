# robocup_team: EE 451 term project, phase one

> **Phase two (real robots), 22.12.2026:** see `docs/STRATEGY.md` for the current team (roles K, D and Z or Z2) and
> `TEAM_NOTES.md` for what we learned on the robots. The text below describes phase one (roles A, B, C, simulation).

Developed by Tim Bendele, 16.12.2026.

A ROS 2 (Robot Operating System 2) package in Python that controls the red team in
`robocup_sim`. One node runs per robot. Each robot has one of three simple roles.

The field is split into thirds at x = -1 and x = +1. All rules below are written for a
team whose goal is at x = -3 (the "team frame"). For the blue team, the node turns every
pose by 180°, so the same code plays both sides.

## The strategy

**B: Goalkeeper**
The ball's position decides between three behaviours:
1. HOME: the ball is outside our third (x > -0.9). The keeper waits a little in front of
   our goal at x = -2.7, facing the ball. It copies the ball's y, limited to ±0.45 m, so it
   moves sideways with the ball and stays between the posts.
2. CHARGE: the ball is in our third (x < -1). The keeper drives straight at the ball.
   Coming from the goal, it pushes the ball away from our goal. It aims at the back of the
   ball, so the ball goes 45° towards the nearest side line and not into the middle, where
   the enemy attacker waits. If that line would push
   the ball into our own goal (the ball lies between the keeper and the goal), it blocks
   instead (point 3, using the line ball -> goal centre).
3. BLOCK: the ball is in the last fifth of the field (x < -1.8) and an enemy robot has it
   (is closer than 0.6 m). The keeper goes back to the goal and stands on the line
   enemy robot -> ball -> goal, i.e. where the shot would go. It stands at x = -2.80, right
   in front of the goal line, so the ball (10 cm wide) cannot roll behind it. Its y is
   limited to ±0.485, so it still covers the post.

The 0.1 m gap between -1.0 and -0.9 stops the keeper from switching back and forth. If the
ball lies on the keeper's way, it passes beside it.

**Team rule: making room**
If all three of our robots are within 1 m of each other, the one furthest from the ball
drives 0.5 m away from it (for at most 1 s) and then lines up again with its normal role.
The attacker never backs off; if the attacker is the furthest, nobody backs off.
After that, the rule rests for 3 s. Every robot sees all the poses, so all three robots
reach the same decision without sending messages.

**C: Defender**
1. The blue attacker is the enemy robot closest to the ball. Its shot line is the line
   blue attacker -> ball, continued towards our goal. If that line doesn't point towards
   our goal, the defender uses the line ball -> our goal centre.
2. The defender stands where that shot line crosses its own line x = -1.685 (front edge of
   our area + robot radius + 15 cm). When the ball is in the middle third, it steps up to
   0.8 m behind the ball, between x = -1.685 and x = -0.3.
3. It keeps at least 0.5 m away from the line ball -> our red attacker, so it is never
   directly behind our own attacker. Our attacker is the teammate closest to the ball
   outside our area. If the point is too close to that line, it moves sideways.
4. If the ball is behind its line (closer to our goal), the ball belongs to the keeper. The
   defender stays on its line, 0.6 m beside the ball.
5. It never chases the ball. It blocks with its body and faces the ball.

**A: Attacker (aggressive)**

It checks these situations in this order and does the first one that applies:
1. PROTECT: in the last minute of the 5-minute match, when we lead, the attacker stops
   attacking. While the ball is in the enemy half, it waits just behind the middle line
   (x = -0.3) at the ball's y, facing it.
2. RETREAT: when the ball rolls towards our goal (faster than 0.15 m/s, i.e. the enemy
   attacks) and the attacker is on the enemy side of it, it runs back. It goes behind
   the middle line and past the ball (0.5 m goal-side of it, 0.6 m beside it), backwards
   if that is quicker, never into our area.
3. WAIT: when the ball is in a penalty area it may not enter, it waits outside, behind
   the ball.
4. BREAK A STAND-OFF: when it tries to play the ball but neither it nor the ball moved
   more than 5 cm in 1 s (an enemy robot in the way, or the ball jammed), it backs off
   20 cm. Then it pushes the ball 60° to the side away from the enemy for 2 s, never
   backwards towards our goal.
5. PUSH: when it is behind the ball, within 8 cm of the line and 25° of the direction, it
   drives through the ball:
   - DRIBBLE at 0.45 m/s towards the shooting spot, so the ball stays with the robot,
   - SHOOT at full speed (0.72 m/s) when the target is the goal.
   It stops pushing when it is clearly off the ball (more than 15 cm off the line).
6. GO AROUND: on the wrong side of the ball, it first drives to a point beside the ball,
   so it never pushes the ball towards our goal.
7. ALIGN: otherwise, it drives to the point 0.28 m behind the ball on the line and turns
   to face the target.

How it chooses where to push:
* It plays the ball where it will be in 0.3 s (ball position + ball velocity × 0.3).
* The target is the shooting spot S = (1.5, 0) in front of their area. When the ball is
  in the shooting zone (x > 1.2, |y| < 0.5), the target is the enemy goal: 0.3 m beside
  the centre, on the side the enemy keeper does not cover. The keeper is the enemy robot
  closest to their goal; the side only changes when the keeper is 10 cm past the middle.
  With the ROS parameter `aim_side: false`, it aims at the centre.
* Ball at a wall: if the point behind the ball is outside the field, the robot could
  never get there. Then it pushes the ball along the wall towards the enemy side.
* It never backs off to make room (team rule).

*Why the shooting spot:* a pushed ball leaves at most at the robot's top speed (0.72 m/s)
and then rolls only about 1.1 m. We may not enter their area, so only a straight shot from
just in front of the area reaches the goal line. Diagonal shots from the side stopped short
in the tests.

**Safety filter (all roles, every command)**
* Collisions (rules 2/3): the robot that moves towards the other is responsible. So the
  speed towards any robot closer than 0.9 m is limited, and it is zero at 0.36 m centre
  distance. If an enemy robot drives at us, we stop: a robot standing still is never
  responsible.
* Penalty areas (rules 4/5): attacker and defender treat both areas as forbidden. The
  goalkeeper treats only the enemy area as forbidden, so it is the only one of us in our
  area. Near an area the robot slows down so it can always stop 5 cm before the edge.
  While the attacker pushes the ball, the distance is only 1.2 cm, which gives the shot
  more speed. If a path crosses an area, the robot drives around it via its corner.
  When the attacker waits next to an area, it keeps 15 cm of space so that a bump does not
  push it in.
* Stuck: if the robot is commanded to move but does not move for 1.2 s, it backs off for
  0.6 s.

## Control

* Wheel speeds: `w_l = (v - w L/2)/r`, `w_r = (v + w L/2)/r` (r = 0.036 m wheel radius,
  L = 0.26 m wheel separation, at most 20 rad/s).
* Go to a point: with alpha the angle between the heading and the direction to the target,
  `w = k alpha` and `v = v_max cos^2(alpha)`. The robot turns first, then drives, and
  slows down near the target.

## Build and run

```bash
cd ~/ros2_ws/src            # robocup_sim must be in the same workspace
cp -r <this folder> robocup_team
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch robocup_team match.launch.py                    # field + referee + red team vs random walk
ros2 launch robocup_team match.launch.py opponent:=team     # vs our own team on blue
ros2 launch robocup_team match.launch.py opponent:=pro      # vs a more nuanced test team (opponents.py)
ros2 launch robocup_team match.launch.py opponent:=chaser   # vs three careless ball chasers
ros2 launch robocup_team team.launch.py                     # only our team (roles B,A,C for robots 1,2,3)
ros2 topic echo /red_2/mode                                 # what a robot is doing
```

`robocup.launch.py` starts a random walk on all six robots, which would fight our nodes, so
`match.launch.py` is a copy of it that drives only the blue robots.

Offline test without ROS:
`python3 -m robocup_team.testing.sim2d --blue pro_B,pro_A,pro_C --video m.mp4`, `python3 -m pytest test -q`.

Tunable values for Gazebo or the real robots are in `config/team.yaml` (ROS parameters).
All other numbers are in `robocup_team/parameters.py`.

## Files

```
robocup_team/
  parameters.py    every number used by the team (the "header file")
  player_node.py   ROS 2 node: poses in, wheel commands out
  player.py        world model + role + safety filter + wheel conversion (no ROS)
  roles.py         the three roles and the team rule (the strategy above)
  motion.py        go-to-point, turn, safety filter, wheel kinematics, stuck detection
  nav.py           way around a penalty area via its corner
  world.py         poses and velocities of the robots and the ball
  field.py         field geometry, team frame
  geom.py          small math helpers
  mocap.py         reading the lab's motion capture topic (/mocap/rigid_bodies)
  testing/         TEST TOOLS for the simulation, not part of the strategy:
    sim2d.py       offline 2-D simulator
    render.py      video of a sim2d match
    opponents.py   the more nuanced test opponent (pro_A, pro_B, pro_C)
config/
  team.yaml          ROS parameters for the simulation
  real_robot.yaml    ROS parameters for the real robots (topics, camera transform, margins)
  real_field.yaml    the measured real field (made by tools/make_field_yaml.py)
launch/
  match.launch.py    simulated match in Gazebo
  team.launch.py     the three players of one team (simulation)
  real_robot.launch.py   one player on a real robot
tools/
  read_probe.py          guided probe measurement of the field -> measured_points.yaml
  make_field_yaml.py     probe measurements -> real_field.yaml + camera transform
  measure_camera.py      measures noise, rate, delay and offsets of the camera system
```

## Coding guidelines

The course guidelines are written for C/C++. This package is Python, so they are applied
like this:
* Every file starts with a header: Date, Developed by, Project, Summary.
* Every class and function has a comment block: Summary, Input, Output, Additional info.
* All numbers are named constants in `parameters.py`, the Python counterpart of a header
  file. No function call contains a magic number. (Plain math such as `max(x, 0.0)` and
  list indices are left as they are.)
* One statement per line, spaces around operators (checked with pycodestyle), and every
  logical block is commented.
* Every loop has a single exit (no `break`). Variable names are written out.
* The `main` function of the node only starts the node and stops the robot.

The test tools in `testing/` have the same header and comment blocks, but they were not
fully restyled. They are optional: the node works without them (only the `pro` opponent
is then missing).

## Real robots (phase two)

**1. Measure the field with the probe.** `tools/read_probe.py` asks for one point
after the other, averages the probe position (rigid body `probe1` on
`/mocap/rigid_bodies`) for 1 s at each point, and writes `tools/measured_points.yaml`.
It asks for:
* the two posts of each goal,
* the two front corners of each penalty area,
* the centre spot,
* the inner corners of the walls.

The robot names are not needed here (press Enter); they are given when the robot starts.

Hold the probe vertical: its marker is about 30 cm above the floor, so a tilt of 1° moves
the reading by 5 mm.
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/src/robocup_team
python3 tools/read_probe.py --corners 8          # 4 for a rectangular field
python3 tools/make_field_yaml.py tools/measured_points.yaml config/real_field.yaml
```
`make_field_yaml.py` writes the field file and prints:
* `frame_origin_x`, `frame_origin_y`, `frame_rotation`: the transform from the motion
  capture frame to the field frame (origin at the centre spot, x from the red goal to the
  blue goal). Copy them into `config/real_robot.yaml`.
* warnings if the two halves of the field differ (the robots assume a symmetric field).

**2. Set the rest** in `config/real_robot.yaml`:
* `ball_source: "markers"`: the ball is an unlabeled marker on `/mocap/markers`. The robot
  takes the unlabeled marker at ball height, inside the field, not on a robot, and
  closest to the last ball position,
* `command_topic`: the robot's wheel topic,
* the margins and the delay, from `tools/measure_camera.py`.

**3. Build and start one robot:**
```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
ros2 launch robocup_team real_robot.launch.py robot:=robot5 role:=A team:=red \
    red:=robot4,robot5,robot6 blue:=robot1,robot2,robot3
```
`red` and `blue` are the robots of this game (they change from game to game).
After any change to a file in `config/`, build again before starting.

## Offline results (5-minute matches, fouls punished with 30 s removal)

Against the more nuanced test team (`opponent:=pro`): 20 matches, 0:1 goals, 0 fouls.

Against the random walk and three careless chasers: 8 matches, 36:0 goals, 0 fouls.

In matches against our own team, breaking stand-offs and pushing along the wall cut the
time the ball lies still from 70% (phase-one attacker) to 61%. Dribbling and aiming at the keeper's open side
matter mostly on the real field, which the 2-D simulator cannot show well.

The careless chasers can sometimes shove one of our robots into our own area. Shots are
weak in this simulator, so these matches will be low-scoring.
