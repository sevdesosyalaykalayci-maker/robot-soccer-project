# Defender (role D): strategy and setup

## Idea
The old defender tried to drive around behind the ball. While an opponent was pushing the ball, this took too long and the defender fell behind. The new defender does not chase the ball, it **cuts off the opponent**.

## How does it decide?
1. **Is there a threat?** Blocking starts when the ball is in our zone (x < -0.3 m), an opponent is closer than 0.5 m to the ball, and that opponent is not pushing it away from our goal.
2. **Where will the ball go?** A pushed ball rolls along the line from the opponent's centre through the ball. Because the opponent wants to reach our goal, we blend this with the line from the ball to our goal (25% push direction, 75% goal direction).
3. **Where should it stand?** Points every 5 cm along this line are tested. The ball's arrival time is compared with the robot's, and the first point the robot reaches 0.4 s before the ball is chosen.
4. **How should it stand?** **Sideways** to the line. A differential-drive robot cannot slide sideways. If it faced the ball, it would have to turn 90° before moving to the side. Standing sideways, it follows the ball by driving forwards and backwards, like a goalkeeper.
5. **What if the ball stops?** It does not wait at a ball that has been still for 3 s, but plays it for 2 s. The aim is to respect rule 7 (do not hide the ball from others).
6. **When there is no threat**, Tim's zone teamwork runs unchanged: the defender plays the ball in our half, the attacker in the opponent's half.

The change from blocking to playing is not sudden, the two are blended smoothly. The penalty-area and collision filter still checks every command.

## Rule change (22.12.2026)
The penalty area was halved and no robot may be inside it (we took this to include the goalkeeper). In `config/real_robot.yaml`:

| What is halved | `area_depth_scale` | `area_width_scale` |
|---|---|---|
| Depth (default in the package) | 0.5 | 1.0 |
| Width | 1.0 | 0.5 |
| Both | 0.5 | 0.5 |

- `empty_areas: true` keeps every role out of both penalty areas. Do not also shrink the area in `real_field.yaml`, or it is halved twice.
- The goalkeeper now stands just in front of the area (0.4 m). The defender waits 0.9 m in front of it so that the two do not collide.
- **All three robots must use these settings.** The old goalkeeper package stands inside the penalty area, which is now a foul.

Results with the new rule against opponents that attack the ball, 16 matches each, per match (old defender D1 / new defender D):

| What is halved | Goals conceded | Ball entering our penalty area |
|---|---|---|
| Depth | 1.00 / 0.25 | 4.1 / 2.9 |
| Width | 0.12 / 0 | 5.3 / 3.6 |
| Both | 0.94 / 0.50 | 4.1 / 2.3 |

Per match, our defender entered the area about 0.1 times and the goalkeeper 0.1-0.4 times. Violations are rarer, but not zero.

## Simulation results (old rule)
How often the ball entered our penalty area per match (5 min):

| Situation | Matches | Old (D1) | New (D) |
|---|---|---|---|
| Opponents that attack the ball | 16 | 7.2 | 2.9 |
| Same, with more delay (0.15 + 0.15 s) | 12 | 6.5 | 4.0 |
| Same, with the phase-one goalkeeper B | 12 | 6.4 | 5.3 |
| Opponents that keep their distance | 12 | 0.25 | 0 |

Limits:
- The results come from a simple 2D simulator. Nothing was tested in Gazebo or on a real robot.
- Our team scored no goals in these matches. The new defender improves the defence, not the attack.
- Against opponents that keep their distance, the ball gets stuck more often (5.4 times per match instead of 3.2). The referee moves a stuck ball (rule 10).
- With more delay, the defender made 0.5 collision fouls per match (the old one 1.4).

## Installing on the robot
1. Sign in to GitHub on the robot's Pi (the repository is private).
2. Install (if `~/ros2_ws/src/robocup_team` already exists on the Pi, move it out of `src` first):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
```
3. The field file (`robocup_team/config/real_field.yaml`) is included, no separate file is needed.
4. Build:
```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```
5. Start (keep the driver running in another terminal and change the robot names for each match):
```bash
ros2 launch robocup_team real_robot.launch.py robot:=robot2 role:=D team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2
```

## Check the field file (walls were not measured)
The goal lines, goal width and penalty area come from the measurements in Tim's notes. **The side walls and cut corners are simulation values.** To check them:
1. Keep the robot driver **off** (the robot must not move) and start only `real_robot.launch.py`.
2. Push the robot by hand against a side wall. In the log line `me x .. y ..`, y should be about +2.33 or -2.33 (2.5 m minus the robot radius).
3. Push the robot against the wall of a cut corner. The sum of x and y without their signs should be about 4.58.
4. Put the robot in the middle of the field: x and y should be close to zero. If they are far off, the camera transform (`frame_origin_x/y`, `frame_rotation`) does not fit.
5. If the difference is more than 5 cm, note the x and y values and correct the `boundary` line.

## First test on the field
1. For the first test, set `block_speed: 0.3` in `config/real_robot.yaml`.
2. Put a teammate's robot behind the ball, list it as an opponent, and push the ball slowly towards our goal by hand. The log should show `mode block` and the robot should move in front of the ball.
3. If it does not overshoot, raise the speed to 0.4, then 0.5.
4. If there are problems, go back to the old defender with `role:=D1`.
