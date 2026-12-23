# Strategy and match plan (v6)

Team: goalkeeper (`K`), defender (`D`), striker (`Z`, or the option `Z2`). The robots do not send messages. All three see
the same camera data and decide by the same rules. Everything is calculated in the team frame: our goal is at -x.

## Rules we play by
| Rule | Setting in `config/real_robot.yaml` |
|---|---|
| Penalty areas are half as deep (0.5 m from the goal line) | `area_depth_scale: 0.5` |
| Defender and striker stay out of both penalty areas | `empty_areas: true` |
| Our goalkeeper may be in our own area | `keeper_in_area: true` |
| Goal width 2.85 m, between the posts on the back wall (probe, 23.12.2026: posts at y = -1.49 and +1.36 m) | `goal_width: 2.85` |

Do not change the sizes in `config/real_field.yaml` as well. The code halves the area itself. If the goal
changes, write the new width in metres in `goal_width` on all three robots. No rebuild is needed when the package was built with
`--symlink-install`, only a restart.

## Who does what
| Ball | Goalkeeper | Defender | Striker |
|---|---|---|---|
| Our half, enemy has it | Closes the goal | Gets in front of the enemy and blocks | Escorts beside the ball |
| Our half, free ball | Closes the goal | Pushes it towards the striker | Escorts beside the ball |
| Enemy half | Closes the goal | Guards between ball and goal | Plays the ball to the enemy goal |
| In our area | Pushes a slow ball out to the side | Waits outside | Waits outside |

Handover between defender and striker: the defender owns the ball behind x = -0.3 m, the striker beyond x = +0.3 m. In
between the owner keeps it, so they do not switch back and forth.

## Goalkeeper (`robocup_team/keeper.py`)
1. It moves on a line 0.3 m in front of the goal line, parallel to it.
2. On this line it stands where the line ball -> middle of our goal crosses it.
3. If the ball rolls towards our goal, it goes to the point where the ball itself will cross the line.
4. It stands along the line and does not face the ball. A differential-drive robot cannot move sideways, but this way it
   follows the ball by driving forwards and backwards, without turning first.
5. It clears a slow ball in our area forwards and to the side, but only if the ball is in front of it, so it does not push
   the ball into our own goal.

## Defender (`robocup_team/defender.py`)
1. It blocks when an enemy is closer than 0.5 m to the ball and does not push it away from our goal. Behind x = -0.3 m
   always, in midfield (up to x = +0.3 m) only if the ball comes towards us and our striker does not have it.
2. It predicts the ball's line: 25 % direction enemy -> ball, 75 % direction ball -> our goal.
3. It drives to the first point on this line that it reaches 0.4 s before the ball.
4. It drives there forwards or backwards, whichever is quicker. There it stands across the line and follows the ball
   forwards and backwards, like the goalkeeper.
5. If the ball lies still for 3 s, it plays the ball for 2 s. We may block a shot, but not keep others from the ball (rule 7).
6. While the striker has the ball, it guards 1.3 m in front of our area on the line ball -> our goal. With an enemy within
   1 m of the ball it does not leave this line.
7. If the striker is off the field or not seen for 1 s, it stays in our half and does not chase the ball.

## Striker
`Z` behaves exactly like Tim's version. `Z2` is an option with a stronger shot, see [NOTE_FOR_TIM.md](NOTE_FOR_TIM.md).

## Results in the offline 2-D simulator
**Nothing in this version has been tested on the real robots yet.**

Defender alone against one attacking robot, 160 random attacks per number. How often the ball reaches our area:

| | Tim's zone defender (`D1`) | v5 | v6 |
|---|---|---|---|
| Normal delay (0.05 s camera + 0.1 s robot) | 71 % | 40 % | 3 % |
| More delay (0.15 + 0.15 s) | - | 31 % | 6 % |
| Camera pauses (25 per min) | - | 48 % | 12 % |

Whole team, v5 -> v6, per match of 5 min:

| Matches | Ball enters our area | Robot contacts |
|---|---|---|
| Aggressive enemies (14 starts) | 1.9 -> 1.4 | 0 -> 0 |
| Aggressive enemies, camera pauses (15 starts) | 2.4 -> 2.3 | 0.34 -> 0.10 |

In whole matches the gain is much smaller than in the drill. The price: against careful enemies the ball is in our half 33 %
of the time instead of 21 %, because the defender holds its position in midfield instead of going to the ball.

Goalkeeper alone (measured with v5, its code is unchanged), 200 shots on target per row, goals conceded:

| Goal width | Old goalkeeper base (stands still) | New goalkeeper |
|---|---|---|
| 1.2 m (now) | 125 | 1 |
| 1.8 m | 131 | 19 |
| 2.4 m | 141 | 57 |

With more delay (0.15 s camera + 0.15 s robot) the new goalkeeper concedes 2, 38 and 86. A much wider goal therefore needs
the defender to block early.

Whole team (v5) against aggressive robots, 18 matches of 5 min, per match:

| | Old goalkeeper base | New goalkeeper |
|---|---|---|
| Goals conceded | 0.33 | 0 |
| Ball enters our area | 2.8 | 1.6 |

**We did not score in any of these matches.** Robots on both sides of the ball stop each other in midfield. Scoring is the
biggest open problem.

## Install (on all three robots)
If `~/ros2_ws/src/robocup_team` already exists, move it out of `src` first. The repository is private, so sign in to
GitHub on the Pi before cloning.
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```

## Start
Start the robot driver in its own terminal first (`create_1.launch` for the Creates, see `TEAM_NOTES.md`). Example: robot1
is the striker, robot2 the defender, robot3 the goalkeeper. Change the names for every game. Playing blue: `team:=blue`,
with our robots in `blue:=`.
```bash
# striker
ros2 launch robocup_team real_robot.launch.py robot:=robot1 role:=Z team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2
# defender
ros2 launch robocup_team real_robot.launch.py robot:=robot2 role:=D team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2
# goalkeeper
ros2 launch robocup_team real_robot.launch.py robot:=robot3 role:=K team:=red red:=robot1,robot2,robot3 blue:=robot4,robot5,robot6 attacker:=robot1 defender:=robot2
```

## First tests on the field
1. **Log check:** the start log must show about `penalty area: 0.50 m deep` and `goal 2.85 m wide`.
2. **Walls:** the side walls in `real_field.yaml` are simulation values. With the driver off, hold a robot
   against a side wall: y in the log should be about +-2.33. At a cut corner |x| + |y| should be about 4.58.
3. **Goalkeeper:** set `keeper_speed: 0.3`, start only the goalkeeper and move the ball slowly from side to side. It should
   follow on its line (`mode keeper_line`) without overshooting. Then roll the ball at the goal. Raise the speed to 0.4, 0.5.
4. **Defender:** set `block_speed: 0.3`, list a teammate's robot as an enemy, put it behind the ball and push the ball
   slowly towards our goal. The log should show `mode block`. Watch it when it drives backwards. Then raise the speed.
5. **Fallbacks:** `role:=K0` (goalkeeper that only stands) and `role:=D1` (Tim's zone defender).
