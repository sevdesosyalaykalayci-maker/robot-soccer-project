# TEAM NOTES - EE 451 RoboCup phase two (real robots)

Shared knowledge of the team (attacker: Tim Bendele; goalkeeper and
defender: teammates). Written so that a person OR an AI assistant helping a
teammate can read it first and not repeat our mistakes. Keep it updated:
add what you learn at the end (changelog), with the date.

Last update: 21.12.2026 (12)

## 1. Facts about the setup (verified on the real robots)

| Item | Value / how |
|---|---|
| Robot | iRobot **Create 1** (NOT Create 2). Driver: `ros2 launch create_bringup create_1.launch` |
| Robot computer | Raspberry Pi on each robot, Ubuntu + ROS 2 Jazzy, reached with TeamViewer |
| Drive command | `geometry_msgs/Twist` on `/<ROBOT_NAMESPACE>/cmd_vel` (`linear.x` m/s, `angular.z` rad/s). `echo $ROBOT_NAMESPACE` on the Pi (e.g. `pi10`) |
| Create 1 limits | about 0.5 m/s; the driver clips faster commands |
| Attacker robot | **Kobuki** (robot6 on 21.12.), driver `ros2 launch kobuki_node kobuki_node-launch.py`, drive topic also `/<ROBOT_NAMESPACE>/cmd_vel` (lab setup; `/commands/velocity` does not exist). Heading offset measured -0.6 deg (fine). It drove 38 cm of 50 cm commanded in the straight test (slow start / smoothing). Radius ~1 cm larger than the Creates -> `attacker_area_extra 0.04` m is added to both penalty-area margins for the attacker roles. A DIFFERENT, faster robot: max 0.7 m/s. Goalkeeper and defender stay on 0.5 m/s robots. In `config/real_robot.yaml`: `max_command_speed 0.5` for all, `attacker_max_command_speed 0.7` for the attacker roles (A L S I R Z). If the attacker robot is not a Create, check its driver start command and drive topic (`ros2 topic list`, `ros2 topic info -v`) before the first run |
| Positions | OptiTrack via mocap4r2: `/mocap/rigid_bodies` (`mocap4r2_interfaces/msg/RigidBodies`, ~115 Hz), body names `robot1..robot7`, `probe1` |
| Ball | NOT a rigid body: an **unlabeled marker** (name empty, id -1) on `/mocap/markers`, height ~0.04 m. A second stray marker is often on the floor ("2 ball candidates"); the node follows the candidate closest to the last ball |
| Heading of the rigid bodies | correct: measured robot1 drives straight with 0.0 deg heading offset |
| Field | measured with `probe1` (tools/read_probe.py -> tools/make_field_yaml.py). Camera -> field: `frame_origin_x -0.5527`, `frame_origin_y 0.5470`, `frame_rotation 1.5640` rad. Goal lines x = +-3.011 m, goal half width 0.597, penalty areas 0.999 deep, half width 0.980. The field file is `config/real_field.yaml` on pi10 (copy it to your Pi) |
| Robot names | change from game to game: give them at start (`red:=robot1,robot2,robot3 blue:=...`). Never write an empty list (`blue:=` alone is a launch error), leave it out instead |
| Red/blue side | everything is computed in the TEAM FRAME (our goal at -x). If the robot attacks the wrong goal, use the other `team:=` colour |

## 2. Mistakes we made (do not repeat)

1. **Wrong driver launch file.** `create_2.launch` on a Create 1: "failed to
   receive data from Create" (different serial speed). Use `create_1.launch`.
   Reading the serial port at the wrong speed shows garbage characters.
2. **Driver not running.** Without the driver nothing listens on
   `/<ns>/cmd_vel`; the attacker sends commands and nothing moves. Check:
   `ros2 topic info /$ROBOT_NAMESPACE/cmd_vel` -> `Subscription count: 1`.
3. **Simulation strategy on the real robot.** The phase-one attacker (many
   modes, fast turning, stand-off rule) spun and overshot. Real positions
   arrive ~0.1-0.2 s late; a turn gain tuned for the simulation overshoots.
4. **Hard mode switches** (drive to point -> stop -> turn on the spot -> push)
   = the rotate-translate-rotate scheme of the course book (Example 14.20).
   Every switch = stop, turn, overshoot, correct. Use one smooth law and
   targets that move gradually (see 4.).
5. **Driving exactly onto a point:** the direction to a point under the robot
   jumps around -> spinning. Never "arrive" while driving; within a few cm
   only turn.
6. **Rules that compare "did not move in 1 s"** fire falsely when the real
   robot turns slowly on the spot (our stand-off rule did).
7. **Decoding the camera messages the normal ROS way in Python** on the Pi
   (two big messages, 120 Hz each) -> positions came late and in bursts (pauses
   of seconds). Fixed with a byte reader (`fast_mocap.py`, verified against
   2,549 recorded messages) and "newest message only" subscriptions.
8. **`ros2 bag record` while testing** = a second full receiver of both
   camera topics: the data rate collapsed (recorded 9 msgs/s, 6 s pauses, 6,404
   lost messages). Only record when needed, and then expect worse driving.
9. **A part of the robot crossed the enemy penalty line** (seen on the real
   field, never in the offline simulator). Likely causes: blind driving
   through data gaps close to the area, the Create braking more gently than
   assumed, the delay. Fixed: no blind driving within 0.6 m of a forbidden
   area; real margins `area_margin 0.15`, `shot_area_margin 0.12`,
   `latency 0.3`, `area_deceleration 1.5`. Still unmeasured: whether the
   rigid-body centre is the robot centre (`measure_camera.py spin`) - an
   offset there pushes the robot's front over the line.
10. **Playing against a moving enemy robot fell apart** (robot6 vs robot7):
   drove all over the place and sometimes into the enemy. Suspected: when the
   enemy hides the ball, the only ball candidate left is the stray marker on
   the floor -> the ball "jumps" there and our robot drives off. Fixed: the
   ball may not jump more than 0.4 m while it was seen in the last 1 s; markers
   close to ANY rigid body are ignored. Robot avoidance now subtracts the
   distance an enemy drives towards us during the latency; the attacker keeps
   4 cm more distance to robots too. Verify with the debug log (11.).
11. **Debug without network load:** `debug_log: true` writes one CSV line per
   control step to `~/robocup_logs/<robot>_<date>_<time>.csv` on the Pi (own
   pose, pose age, ball, number of ball candidates, mode, safety reason,
   commands, other robots). Use it instead of `ros2 bag record`.
12. **Robots NOT in the start lists were invisible.** The safety filter only
   knew the robots named in `red:=` / `blue:=`; parked or inactive robots on
   the field were driven into. Now every tracked rigid body lower than 0.5 m
   that is not in the lists is an obstacle (seen within the last 1 s).
13. **Stopping in front of a robot is not enough.** The safety filter only
   brakes; the attacker then stood in front of the robot forever. Now the
   steering target is bent towards a pass point 0.65 m beside the robot in
   the way (from 1.2 m on); very close it first turns away to the side.
   Offline: parked robot in the way -> drove around it (closest 0.51 m, contact
   ~0.35 m) and brought the ball forward; against the fast test team the ball
   was in the enemy half 39 % of the time (22 % before), no fouls. Still
   open: a robot standing directly in front of the BALL blocks the push.
14. **Against a moving enemy the attacker hardly went to the ball** (real
   field, robot6 vs robot7). The cautious robot rules (never drive towards a
   robot closer than the stop distance, stand still when an enemy comes at
   us) keep it away from a ball the enemy is at. Offline against the
   aggressive test robot: our robot was at the ball 22 % of the time; with a
   smaller stop distance (0.42 m) and no freezing 24-29 %, no fouls.
   Switches in `config/real_robot.yaml` (no rebuild): `stop_distance`,
   `freeze_on_enemy` (now false), `avoid_robots` (true). Not solved yet -
   needs the debug log of a real game to see what the robot did.
15. **WRONG first diagnosis: "the Kobuki reacts 0.7 s late".** That came from
   correlating commands and measured motion in the debug logs - in a closed
   loop this is not a valid delay measurement. The direct test
   (`tools/measure_reaction.py`: turn command, then see when the cameras
   see the turn) gave **~85 ms** for robot6, and `/pi10/cmd_vel` goes
   straight to the `kobuki` node (no speed smoother). Measure reaction times
   directly, not from logs.
   **Real cause in the logs: data pauses.** On robot6's Pi during the games
   the camera data paused (> 0.25 s) 13-42 times per minute, up to 6.6 s
   (`pose_age` column). During a pause the robot saw a FROZEN heading, kept
   commanding a full turn ("blind" driving) and spun round: hundreds of
   blind decisions with turn commands > 1 rad/s. Fixes: the heading is now
   dead-reckoned through pauses with the commanded turn rates
   (`Player.predict_own_pose`), blind driving max 0.5 s. The pauses
   themselves: CPU is idle, so it is the Wi-Fi link of the Pi - disconnect
   TeamViewer while driving (screen stream), or use SSH (text only).
   Attacker tuning now: `attacker_turn_scale 0.35`, `attacker_max_turn 1.2`,
   `attacker_latency 0.35`, speeds 0.4 / 0.3 / 0.7.
   Same logs: the safety rules for robots never fired (robot7 stood outside
   the field at y = -3.7 the whole time); "2 ball candidates" in almost every
   line - probably the reflective tape gives the ball two markers.
16. **Predicting only the robot's own position forward** (delay compensation)
   while the ball is not predicted puts the robot "into" the ball while
   pushing. In the offline tests prediction made things worse -> off
   (`predict_time: 0.0`).

## 3. Data quality (measured 21.12.2026, robot1 / pi10)

- `ros2 topic hz /mocap/rigid_bodies` alone: ~114 Hz, longest gap 0.18 s.
- With our node (fast reader, events executor): 85-130 poses/s, longest gap
  per 2 s usually 0.1-0.3 s, sometimes 0.4-0.6 s. Pi CPU 90 % idle, our node
  8.6 % -> the remaining gaps are the Wi-Fi.
- TeamViewer uses 12 % CPU and Wi-Fi bandwidth (screen stream): disconnect it
  while the robot drives if the gaps are large.
- The node stops the robot when its own pose is older than 0.25 s
  (`pose_timeout`) but drives on "blind" up to 0.8 s (`blind_time`) if no
  robot is within 0.8 m. The log shows `poses N/s, longest gap M ms`.

## 3b. Using the newest data
- Subscriptions keep only the NEWEST camera message (depth 1, best effort);
  positions are used raw (no filtering), only velocities are estimated over
  a short window (robots 0.08 s, ball 0.06 s).
- `control_on_pose: true`: the robot decides as soon as its own new pose
  arrives (~115 decisions/s) instead of on a 50 Hz timer (saves up to 20 ms);
  the timer only runs the loop when no poses come.
- The 2 s log line shows `decisions N/s` and `camera->Pi M ms` (= Pi clock -
  camera time stamp; only meaningful if the lab PC and the Pi clocks are
  synchronised - if it shows large or negative values, the clocks differ).

## 4. Control that works on the real robot

Steering law (all real-robot roles):
`alpha` = heading error to a target point,
`w = k * alpha`, `v = v_max * cos(alpha)^2 * min(1, distance / 0.2)`.
The robot drives arcs, slows when it has to turn, never stops to turn.
Real-robot settings (`config/real_robot.yaml`): `turn_scale 0.5` (all turn
commands halved), `max_turn 1.5 rad/s`, `turn_acceleration 6 rad/s^2`,
`max_command_speed 0.5 m/s` (Create 1 maximum).
Speeds of the attacker (0.7 m/s robot): `lean_speed 0.55`, `lean_push_speed
0.4`, `lean_shot_speed 0.7` (offline with delay 0.1 + 0.15 s: ball in the
enemy area after 9.6 s on average, 14.0 s with 0.4 / 0.3 / 0.5, no area
fouls in 12 runs). Lower `lean_push_speed` if the taped ball runs away.
Defender `base_speed 0.35`.

Lean attacker (role L), one continuous law with a moving "carrot":
carrot behind the ball -> beside it when the ball is in the way -> through
the ball when we are behind it on the push line; the weights change
gradually, the carrot is smoothed (~0.15 s), the push is "sticky" once
started. Offline test (delay 0.05 + 0.1 s, 6 starts): one flowing run from
every start to the enemy penalty area.

Drift correction while pushing: heading = direction to the ball + K * (angle
between ball direction and wanted direction). Offline over 16 random
situations: K = -0.5 -> ball in the enemy area after 21.5 s on average,
K = 0 -> 30.5 s, K = +0.5 -> 34 s. So K = -0.5 (turn half way towards the
wanted direction).

Ball at the wall: push direction turned away from the wall within 0.25 m.
The offline simulator has no wall friction, so it could not show a benefit
(larger distances were slower there); on the real field balls jam at walls.

## 4b. Zone teamwork attacker + defender (roles Z and D)

No messages between the robots: both see the same camera data and decide
the same way (`team_zones.py`).
- **Owner of the ball:** defender when the ball is in our half
  (x < -0.3 m), attacker in the enemy half (x > +0.3 m); in between the
  owner keeps it (hysteresis). The defender hands over only when the
  attacker is level with the ball (not in front of it), or the ball is past
  x = 1.1 m.
- **Supporter:** the attacker escorts the ball beside it (0.6 m to the side
  towards the middle, 0.15 m behind); the defender guards in front of our
  penalty area on the line ball -> our goal.
- **Fluent:** the switch play/support is a weight that changes over ~0.5 s;
  the steering target blends from one to the other, so nobody stops at the
  zone line.
- **Handover lesson (offline):** first version - attacker waiting AHEAD of
  the ball - had to drive around the ball and pushed it back (7 s lost);
  escorting beside the ball fixed that. Second problem: after the handover
  both robots wanted the same spot behind the ball and blocked each other
  (safety filter) - now the defender first backs off diagonally, away from
  the attacker (0.9 m back, 0.8 m to the side), then returns to its guard
  point.
- Offline (delay 0.05 + 0.1 s): ball from our half (x = -1.0) to the enemy
  area in ~22 s with one handover; against the fast test team the two robots
  were closer than 0.6 m only 9 % of the time (52 % with L + plain defender).
- Start: `role:=Z attacker:=<attacker name> defender:=<defender name>` on
  the attacker, `role:=D attacker:=... defender:=...` on the defender (both
  need both names). Without the partner's name or when it is not seen, a
  robot plays the ball everywhere.

## 5. Package map (ROS 2 package `robocup_team`)

| File | What |
|---|---|
| `player_node.py` | ROS node: parameters, motion capture (fast reader), field transform, watchdog, drive output (Twist, `{namespace}` from `ROBOT_NAMESPACE`), log |
| `player.py` | one control step: role -> stuck detector -> safety filter -> acceleration limits |
| `lean_attacker.py` | attacker strategies L, S, I, R (real robots) |
| `base_roles.py` | goalkeeper base K, plain defender base D0 (`choose_target`) |
| `team_zones.py` | zone teamwork: zone attacker Z, zone defender D |
| `roles.py` | phase-one simulation roles A, B, C (keep for the simulation) |
| `motion.py` | safety filter (penalty areas, robots), driver limits, stuck detector |
| `field.py`, `world.py`, `geom.py` | field geometry / team frame, tracked poses, helpers |
| `fast_mocap.py` | byte reader for the mocap4r2 messages |
| `testing/sim2d.py` | offline simulator (with `pose_delay` / `command_delay` to imitate the real robots) |
| `tools/` | probe field measurement, camera measurement (`measure_camera.py`) |
| `config/real_robot.yaml` | ALL real-robot settings (no rebuild needed after changes) |

Roles: `A/B/C` simulation (phase one); `L` lean attacker; `S` shooter
(brings the ball to a spot in front of the goal first, then straight in:
reaches the area later than L, but 0.11 m off-centre instead of 0.66 m);
`I` intercept (plays with the predicted ball; fastest offline: 11.5 s vs
14.9 s for L at the new speeds);
`R` lean + runs back between ball and our goal when the enemy has the ball
in our half; `Z` zone attacker and `D` zone defender (teamwork, 4b.);
`K` goalkeeper base; `D0` plain defender base.

## 6. Start (each robot)
```bash
# terminal 1
ros2 launch create_bringup create_1.launch
# terminal 2
cd ~/ros2_ws && source install/setup.bash
ros2 launch robocup_team real_robot.launch.py robot:=<mocap name> role:=<L|S|I|R|K|D> team:=red red:=<names> blue:=<names>
```

## 6b. Tools for testing (in `tools/`, run on the Pi)
| Tool | What for |
|---|---|
| `analyze_log.py ~/robocup_logs/*.csv` | summary of the debug logs: modes, safety reasons, data pauses per minute, blind hard turning, ball candidates, other robots, ball off the robot axis while pushing (no ROS needed) |
| `measure_reaction.py --robot <name>` | reaction time command -> motion (wheels and cameras) |
| `measure_camera.py still/straight/spin/delay/pair/point --robot <name>` | camera noise, heading offset, marker centre, delay, distances |
| `read_probe.py`, `make_field_yaml.py` | measuring the field with the probe |

## 7. Open issues
- **Camera data pauses on the Pis** (robot6 in the games: 13-42 pauses
  > 0.25 s per minute, up to 6.6 s) - the biggest problem. Test without
  TeamViewer / with SSH, compare `poses N/s, longest gap` in the log.
- Remaining Wi-Fi gaps (0.2-0.6 s). If they get worse when all groups test:
  ask the course assistant whether the lab PC can publish a small message with
  only the robot poses and the ball.
- Marker centre vs robot centre not measured yet (`measure_camera.py spin`).
- The offline simulator's ball rolls less far than on the real floor and has
  no wall friction: use it for flow/safety, not for exact numbers.
- Zone teamwork (Z + D) is tested offline only. Goalkeeper is still only
  the base (stands in the goal).
- The ball is taped with reflective tape and does not roll straight; a
  small V/U-shaped catcher at the robot front would keep it centred (ask the
  course assistant whether that is allowed).

## 8. Changelog
- 22.12.2026 (v6): defender D reworked (`defender.py`). It retreats backwards in front of an attack instead of turning
  first, stays on the line ball -> our goal when an enemy is near the ball, guards 1.3 m in front of our area, blocks a
  coming ball from x = +0.3 m on, and stays in our half when the attacker is off the field. Field measured with a tape:
  goal 1.20 m, area 0.495 m deep, end of the back wall |y| = 1.791 m. Offline, one attacker against D, 160 attacks: ball
  in our area 3 % (v5 40 %, D1 71 %); whole matches 1.4 instead of 1.9 times. NOT tested on the real robot yet.
- 22.12.2026 (v5): team = goalkeeper K, defender D, attacker Z (or Z2). New goalkeeper (`keeper.py`): stands on a line
  0.3 m in front of the goal line, parallel to it, and follows the ball; clears slow balls out of the area. Rules now:
  area depth halved, only OUR GOALKEEPER may be in our area (`keeper_in_area: true`). `goal_width` in
  `config/real_robot.yaml` sets the goal width for all roles. Offline: 1 of 200 shots on target went in (old base K, now
  `K0`: 125 of 200). NOT tested on the real robot yet.
- 22.12.2026 (attacker option `Z2`): see docs/NOTE_FOR_TIM.md. `Z` behaves as before.
- 22.12.2026 (rule change): penalty areas halved, no robot may be inside, also not the goalkeeper (later the same
  day: our goalkeeper may, see above). New settings in
  `config/real_robot.yaml`: `area_depth_scale`, `area_width_scale` (check with the referee which one is halved) and
  `empty_areas`. ALL three robots need them: the old goalkeeper base K stands inside the area. Offline only.
- 22.12.2026: new defender D (`defender.py`, by Sevde): gets in front of an enemy attack and stands across the
  attack line instead of chasing the ball. The zone defender is now role `D1`. Handover with Z unchanged. Offline
  only (delay 0.05 + 0.1 s, 16 matches of 5 min against aggressive robots): ball in our area 2.9 instead of 7.2 times
  per match. NOT tested on the real robot yet.
- 21.12.2026 (12): tools/analyze_log.py; one package zip per role (attacker,
  goalkeeper, defender) with a README each.
- 21.12.2026 (11): 0.7 s diagnosis corrected (real reaction ~85 ms); heading
  dead reckoning through data pauses; blind driving 0.5 s;
  tools/measure_reaction.py.
- 21.12.2026 (10): attacker-only turning / delay settings after the log
  analysis; attacker speeds 0.4 / 0.3 / 0.7.
- 21.12.2026 (9): switches `freeze_on_enemy` (off), `avoid_robots`;
  `stop_distance` 0.42 m.
- 21.12.2026 (8): decisions triggered by each new own pose; camera->Pi delay
  in the log.
- 21.12.2026 (7): all tracked bodies are obstacles; driving around robots in
  the way (`avoid_robots` in lean_attacker.py, also used by Z and D).
- 21.12.2026 (6): ball jump filter, all rigid bodies excluded as ball, enemy
  motion in the robot avoidance, debug CSV log on the robot.
- 21.12.2026 (5): attacker on robot6 (Kobuki) scored a goal; one part went
  barely into the enemy penalty area -> attacker keeps 4 cm more distance
  (`attacker_area_extra`). New start argument `command_topic:=` for robots
  with another drive topic (not needed for the lab Kobuki).
- 21.12.2026 (4): attacker on a faster robot (0.7 m/s): own speed limit
  `attacker_max_command_speed`, attacker speeds 0.55 / 0.4 / 0.7. Offline zone
  teamwork against the fast test team: ball in the enemy half 22 % of the
  time (1 % with the 0.5 m/s attacker).
- 21.12.2026 (3): zone teamwork (roles Z and D) with fluent handover;
  attacker driving speed 0.4 m/s, defender 0.35 m/s. The taped ball does not
  roll straight: dribble (keep contact) instead of hard pushes.
- 21.12.2026 (2): faster attacker speeds; no blind driving near penalty
  areas; larger real penalty-area margins (a robot part crossed the enemy
  line on the real field).
- 21.12.2026: field measured; Create 1 driver; Twist output; fast mocap
  reader; watchdog + blind driving; lean attacker as one smooth law; drift
  correction (K = -0.5); wall rule; strategies S, I, R; bases K, D.
