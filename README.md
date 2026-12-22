# EE 451 Robot Soccer

EE 451 term project (2026), phase two: the ROS 2 Jazzy package of our three-robot soccer team.

## Contents

| Path | What it is |
|---|---|
| `robocup_team/` | ROS 2 package: roles, motion, safety filter, 2D simulator |
| `robocup_team/TEAM_NOTES.md` | What we learned on the real robots. **Read this first.** |
| `robocup_team/config/` | Robot settings (`real_robot.yaml`) and field measurements (`real_field.yaml`) |
| `docs/DEFENDER_STRATEGY.md` | Defender strategy, installation and first test on the field |
| `docs/README_DEFENDER.md` | Detailed guide to the defender package |

## Status (22.12.2026)

- Code: version v3 (goalkeeper, one defender, attacker). v4 (two defenders) was dropped.
- v3 setting: the penalty area has half its original depth and no robot may enter it.
- The task changed again: there is a goalkeeper and the goal gets bigger. The code does not include the new goal size yet.
- The new defender (role `D`) has only been tested in the 2D simulator, not on a real robot.
- The side walls and cut corners in `real_field.yaml` are simulation values. Check them on the field.
- The v3 goalkeeper hardly moves and does not clear the ball.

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
