# EE 451 Robot Soccer

EE 451 term project (2026), phase two: the ROS 2 Jazzy package of our three-robot soccer team.

## Contents

| Path | What it is |
|---|---|
| `robocup_team/` | ROS 2 package: roles, motion, safety filter, 2D simulator |
| `robocup_team/TEAM_NOTES.md` | What we learned on the real robots. **Read this first.** |
| `robocup_team/config/` | Robot settings (`real_robot.yaml`) and field measurements (`real_field.yaml`) |
| `docs/STRATEGY.md` | Strategy and match plan: roles, rules, start commands, first tests on the field |
| `docs/NOTE_FOR_TIM.md` | Striker option `Z2` and how it differs from `Z` |
| `docs/README_DEFENDER.md` | Tim's guide to the defender package: robot setup, tuning, debugging |

## Team

| Role | Robot | Code |
|---|---|---|
| `K` | Goalkeeper: follows the ball on a line in front of the goal | `robocup_team/robocup_team/keeper.py` |
| `D` | Defender: gets in front of the enemy, retreats with the attack and blocks | `robocup_team/robocup_team/defender.py` |
| `Z` | Striker, Tim's version, behaviour unchanged | `robocup_team/robocup_team/team_zones.py` |
| `Z2` | Striker option with an earlier, stronger shot | `robocup_team/robocup_team/team_zones.py` |

## Status (22.12.2026)

- Code: version v6.
- **Nothing in v6 has been tested on the real robots yet**, only in the 2D simulator.
- The penalty areas have half their original depth. Only our goalkeeper may be in our own area.
- Goal width: 2.85 m, between the two posts on the back wall (measured with the probe 23.12.2026: posts at y = -1.49 and +1.36 m). If it changes, set `goal_width` in `config/real_robot.yaml` on all three robots.
- Open problem: with opponents on the field we did not score in the simulator, neither with `Z` nor with `Z2`.
- The side walls in `real_field.yaml` are still simulation values. Check them on the field.

## Installation

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sevdesosyalaykalayci-maker/robot-soccer-project.git
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robocup_team
source install/setup.bash
```

The repository is private, so sign in to GitHub on the Pi first. If there is already an old `robocup_team` folder in `src`, move it out of `src`. Otherwise colcon finds the same package twice.

## Tests (no ROS needed)

```bash
cd ~/ros2_ws/src/robot-soccer-project/robocup_team
python3 -m pytest -q test
```

## Working together

1. Before you start: `git switch main && git pull`
2. Create your own branch: `git switch -c name/topic`
3. Commit and push: `git add -A && git commit -m "What changed"`, then `git push -u origin HEAD`
4. Open a pull request on GitHub and merge it into `main` after a teammate has looked at it.

In a match, all three robots must run the same version of `main` with the same `real_robot.yaml` settings.

To update a robot that already has the repository, run `git pull` in `~/ros2_ws/src/robot-soccer-project`, then build again with the `colcon build` command above and restart the node.
