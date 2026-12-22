# Defender base for the real robots (role `D`)

> **Update 22.12.2026:** role `D` is now the BLOCKING DEFENDER (`robocup_team/defender.py`). It gets in front of an
> enemy attack and stands across the attack line. The zone defender described below is still there as role `D1`.
> New setting: `block_speed` in `config/real_robot.yaml`. New log mode: `block`. Not tested on the real robot yet.
> **Two defenders, no goalkeeper:** both run `role:=D` with `defender:=<left>,<right>`, the same order on all robots
> (left = seen from our goal). The one of the ball's side plays, the other covers the goal (log mode `cover`).
> **Rule change:** areas halved and empty (also no goalkeeper): `area_depth_scale`, `area_width_scale`, `empty_areas` in
> `config/real_robot.yaml`. Where the text below allows the goalkeeper in our area, it is outdated.

From Tim (attacker). This is the same ROS 2 package `robocup_team` that the
attacker uses, with a **base role `D` for you**. Everything around the
strategy already works on the real robots; the strategy itself is yours.

**Read `robocup_team/TEAM_NOTES.md` first** (and give it to your AI
assistant if you use one): what we verified on the real robots, the mistakes
we made, measured numbers, and which control works. Add what you learn there.

**What works already**
- Motion capture: own pose from `/mocap/rigid_bodies`, ball = unlabeled marker
  on `/mocap/markers` (fast byte reader, because the Pi is too slow for the
  normal ROS decoding at 120 Hz).
- Field: our lab field is measured (probe), the camera -> field transform is
  set in `config/real_robot.yaml` (`frame_origin_x/y`, `frame_rotation`).
- Team side: everything is computed in the TEAM FRAME (our goal at -x, enemy
  goal at +x), red or blue is only the `team:=` argument.
- Safety filter: never enters a forbidden penalty area, slows down / stops
  near other robots.
- Drive: `geometry_msgs/Twist` on `/<ROBOT_NAMESPACE>/cmd_vel`, filled in
  automatically from the Pi's `ROBOT_NAMESPACE`.
- Watchdog: stops when the own position is older than 0.25 s (drives on
  "blind" up to 0.5 s if no robot is within 0.8 m; the heading is
  dead-reckoned through such pauses).
- Role `D` now is the ZONE DEFENDER (first simple strategy to test, file
  `robocup_team/team_zones.py`, class `ZoneDefender`): in our half it plays the
  ball and pushes it towards the attacker; when the ball crosses into the
  enemy half and the attacker is level with it, it hands the ball over
  smoothly, steps aside and guards in front of our penalty area on the line
  ball -> our goal. Log modes: `behind`/`push` (playing), `support`/
  `support_ready` (guarding). `D0` is the plain base (only stands).
  Details: TEAM_NOTES.md section 4b.

## 1. Robot setup (Raspberry Pi on the robot)

The robots are **iRobot Create 1** (not Create 2!).

Terminal 1, the robot driver (leave it running):
```bash
ros2 launch create_bringup create_1.launch
```
Good: `Connection established`, a battery percentage, `Ready`.
- `failed to receive data from Create` -> robot off/asleep (press its power
  button), or you started `create_2.launch` by mistake.
- Check the drive: `ros2 topic info /$ROBOT_NAMESPACE/cmd_vel` must show
  `Subscription count: 1`; test with
  `ros2 topic pub -r 10 /$ROBOT_NAMESPACE/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`
  (Ctrl+C stops).

## 2. Install the package

Clone the repository on the Pi (it is private, so sign in to GitHub there first):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
```
**Field file:** `config/real_field.yaml` is already filled in from the measured numbers in TEAM_NOTES.md. The side walls
and cut corners were not measured (simulation values): check them on the field.

Build:
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```

## 3. Start

Find your robot's motion capture name (e.g. `robot3`):
```bash
ros2 topic echo /mocap/rigid_bodies --once | grep "name: robot"
```
Then (driver running in terminal 1):
```bash
ros2 launch robocup_team real_robot.launch.py robot:=robot3 role:=D team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2,robot3
```
- `attacker:=` / `defender:=` the names of our attacker and defender (the
  zone teamwork needs them on both robots).
- `robot:=` your robot's motion capture name; `red:=` / `blue:=` the names of
  this game (they change every game). Leave a list out if you do not know it,
  but never write it empty (`blue:=` alone is an error).
- `team:=` red or blue. If the robot drives to the WRONG goal, red/blue sides
  are swapped: use the other colour.
- Ctrl+C once stops the robot.

The log every 2 s:
`mode defender_home safety ... | me x .. y .. heading .. | ball x .. y .. (n ball candidates) | poses 110/s, longest gap 20 ms`
- `poses` below ~80/s or many `no_data`: the data does not arrive fast enough
  (see 6).
- `ball candidates` more than 1: another marker lies on the floor.

## 4. Where your strategy goes

Zone defender: `robocup_team/team_zones.py`, class `ZoneDefender` (`aim_point` = where you push the ball, `home_point` = where you guard). Simplest start instead: `base_roles.py`, class `DefenderBase` (role `D0`), method `choose_target(self, world)`. It returns **where the robot should stand
now** `(x, y, mode_name)` in the team frame; driving there smoothly and facing
the ball at the end is already done (`BaseRole.play`). If you need more than a
target point (e.g. pushing the ball), override `play()` and return
`(v, w, {'mode': ...})` (forward speed m/s, turn rate rad/s) - the safety
filter checks every command afterwards.

Useful things from the world model (inside your strategy code):
| What | Code |
|---|---|
| own pose | `me = world.my_track()` -> `me.x, me.y, me.heading`, velocity `me.velocity_x, me.velocity_y` |
| ball | `world.ball.x, world.ball.y`, `world.ball.velocity_x/_y` |
| teammates / enemies | `world.teammate_tracks()`, `world.enemy_tracks()` (check `.valid`) |
| our goal / enemy goal centre | `self.field.own_goal_center`, `self.field.enemy_goal_center` |
| penalty areas | `self.field.own_penalty_area`, `self.field.enemy_penalty_area` (`x_min, x_max, y_min, y_max, contains(x, y)`) |
| field size | `self.field.half_length`, `self.field.half_width`, `self.field.goal_half_width` |
| keep a point inside the field | `self.field.clamp_inside(x, y, margin)` |
| helpers | `geom.py`: `clamp`, `wrap_angle`, `unit_vector`, `distance_point_to_segment` |

Ideas to start with:
- Stand on the line ball -> middle of our goal, at the edge of our penalty
  area + 0.3 m, so the ball has to pass you.
- Mark the enemy robot closest to our goal (`world.enemy_tracks()`).
- Stay out of our own attacker's way: not on the line attacker -> ball.

Rules for you: You may NOT enter either penalty area (ours belongs to the goalkeeper). The safety filter already forbids both areas for role D.

Test your strategy offline first (no robot needed, any Linux PC with Python):
```bash
cd ~/ros2_ws/src/robot-soccer-project/robocup_team
python3 -m robocup_team.testing.sim2d --red idle,idle,D --blue random,random,random --time 120
```
It prints the score, fouls and events (`--video match.mp4` draws it, needs
cairo + ffmpeg).

## 5. Tuning (config/real_robot.yaml, no rebuild needed)
| Parameter | Meaning |
|---|---|
| `base_speed` | your driving speed (0.25 m/s; Create 1 max 0.5) |
| `turn_scale`, `max_turn` | softer / faster turning (0.5, 1.5 rad/s) |
| `max_command_speed` | hard speed limit of everything sent to the robot |
| `pose_timeout`, `blind_time` | watchdog: stop after 0.25 s without data, drive blind up to 0.5 s |
| `area_margin`, `stop_distance` | safety distances to penalty areas / robots |

## 6. What we learned on the real robots (save yourselves the time)
- **Create 1, not Create 2:** `create_1.launch`. With the wrong one the driver
  cannot talk to the robot (different serial speed).
- **The drive topic is `/<ROBOT_NAMESPACE>/cmd_vel`** (Twist), not the
  simulation's wheel topic; the node fills it in from `ROBOT_NAMESPACE`.
- **Hard mode switches are bad on the real robot.** Positions arrive ~0.1-0.2 s
  late; "drive - stop - turn on the spot - drive" overshoots at every switch
  and the robot spins. Steer smoothly towards a target point instead
  (`w = k * alpha`, `v = v_max * cos(alpha)^2`), and make targets move
  gradually (blend, filter), not jump.
- **Never let the robot "arrive" exactly on a point while driving towards
  it:** the direction to a point right under the robot jumps around. Stop
  driving within a few cm and only turn (the base does that).
- **Data rate:** alone the motion capture arrives at ~115 messages/s. Running
  `ros2 bag record` at the same time made it collapse (the recorder is a
  second full receiver of both topics). Do not record while testing unless
  you need it. If `poses` in the log is low, check `top` (CPU) on the Pi.
- **Heading of the rigid body is correct** (measured: drives straight, 0 deg
  offset), so you do not need a heading correction.
- Measurement tool: `python3 tools/measure_camera.py --help` (noise, update
  rate, gaps, delay, marker offset when turning, heading offset when driving
  straight; use `--cmd-topic /$ROBOT_NAMESPACE/cmd_vel --cmd-type twist`).

## 7. The attacker strategies (so you know what Tim's robot does)
`Z` zone attacker (the one for teamwork with D): plays the ball in the
enemy half, escorts it beside the ball while the defender has it.
`L` lean: gets behind the ball and pushes it to the goal in one smooth
motion. `S` shooter: first to a spot in front of the goal, then straight in.
`I` intercept: plays with the predicted ball position. `R`: like L, but runs
back between ball and our goal when the enemy has the ball in our half.
The attacker runs on a faster robot (0.7 m/s, own limit
`attacker_max_command_speed`); goalkeeper and defender stay at 0.5 m/s.
The attacker never enters a penalty area; it waits outside when the ball is
in one, so the goalkeeper has to clear balls in our area.

## 8. Debugging and measuring (do this before changing code)
- **Debug log** (automatic, `debug_log: true`): one CSV line per decision in
  `~/robocup_logs/<robot>_<date>_<time>.csv` on the Pi - no network load.
  Summary: `python3 ~/ros2_ws/src/robot-soccer-project/robocup_team/tools/analyze_log.py ~/robocup_logs/*.csv`
  (modes, safety reasons, data pauses per minute, blind hard turning, ball
  candidates, other robots, ball off the robot axis while pushing).
- **Reaction time of your robot:**
  `python3 tools/measure_reaction.py --robot <name>` (turns on the spot;
  robot6 / Kobuki: ~85 ms seen by the cameras).
- **Heading offset / marker centre:** `python3 tools/measure_camera.py straight|spin --robot <name> --cmd-topic /$ROBOT_NAMESPACE/cmd_vel --cmd-type twist`
  (robot1 and robot6: heading offset ~0 deg).
- **Data pauses are the biggest open problem** (13-42 pauses > 0.25 s per
  minute on robot6 in the games). Disconnect TeamViewer while the robot
  drives (it streams the screen over the same Wi-Fi) or use SSH
  (`ssh <user>@<Pi IP>`, IP with `hostname -I` on the Pi). Compare
  `poses N/s, longest gap M ms` in the log with and without TeamViewer.
- Do NOT run `ros2 bag record` on the Pi while playing (it overloaded the data).
- Send logs / outputs to the person or AI helping you together with
  `TEAM_NOTES.md` - it has all measured numbers and past mistakes.

## 9. What is still open (pick something to work on)
- Camera data pauses (see 8.) - measure, find the cause, fix.
- The ball shows 2 markers almost always (reflective tape?) - check with the
  ball off the field; if the tape is the reason, ask whether it can be changed.
- A robot standing directly in front of the ball blocks the attacker.
- Goalkeeper strategy (role K only stands in the goal).
- Defender: better guard position, clearing to the side, tests with Z.
- Team: all three robots together on the real field (zone teamwork tested
  offline only).

## 10. Useful references
- Course book, *Robot Modeling and Control*, chapter 14 (mobile robots):
  Example 14.20 is the rotate - translate - rotate scheme (what NOT to do on
  the real robot); 14.7.3 pose regulation with polar coordinates (smooth
  go-to-pose law); 14.7.4 control of a point ahead of the wheel axle
  (feedback linearization) - a nice smooth way to steer to a point.
- Lecture `mobrob.pdf`: differential drive kinematics
  (v = r(w_r + w_l)/2, w = r(w_r - w_l)/L).
- Create robot ROS driver (topics, parameters, launch files):
  https://github.com/AutonomyLab/create_robot
- Pure pursuit path tracking (Coulter, CMU 1992), the classic smooth
  "steer to a point ahead" method used for the attacker's carrot.

