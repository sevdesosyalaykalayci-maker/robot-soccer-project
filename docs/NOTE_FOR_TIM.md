# Note for Tim: striker option `Z2`

**Your roles are not changed.** `Z`, `L`, `S`, `I` and `R` behave as before. `Z2` is a new role: `Z` with a stronger, earlier
shot. Whether you use it is up to you.

## What we saw in the offline simulator
`Z` did not score on an empty field, without any enemy. The ball rolled into the enemy area and stopped there. Reasons:
1. The weight `pushing` only reaches about 0.6 when the ball touches the robot: contact is at about 0.21 m, but `is_behind`
   is only 1 from 0.28 m on. The carrot then stays close to the ball and the speed-up to `lean_shot_speed` hardly happens.
2. The speed-up starts 0.8 m before the area and fades out at 25 deg heading error.
3. The robot has to brake well before the area, so the ball needs its speed early.

## What `Z2` changes
| Value | `Z` | `Z2` | Constant in `parameters.py` |
|---|---|---|---|
| Factor on `pushing` (limited to 1) | 1.0 | 2.0 | `SHOOTER_PUSH_BOOST` |
| Speed-up starts before the area | 0.8 m | 1.2 m | `SHOOTER_SHOT_ZONE` |
| Heading error where it has faded out | 25 deg | 60 deg | `SHOOTER_SHOT_ANGLE` |

Code: class `ZoneShooter` in `team_zones.py` and three instance attributes in `lean_attacker.py` (`push_boost`, `shot_zone`,
`shot_angle`) whose defaults are the old values.

## Results (offline, delay 0.05 + 0.1 s)
| | `Z` | `Z2` |
|---|---|---|
| Goals in 5 min, empty field (8 runs) | 0 | 13.0 |
| Penalty-area fouls, empty field | 0 | 0 |
| Goals per match with enemies (10 matches) | 0 | 0 |
| Ball enters our area per match (10 matches) | 0.7 | 1.2 |

So `Z2` fixes the shot, but not the duels: with enemies the robots block each other on both sides of the ball. It is also not
better in defence. The simulator's ball rolls less far than the real one, so your real shots may already be better than this.

## How to try it
Use `role:=Z2` instead of `role:=Z`, everything else stays the same. Please test it first on an empty field: it reaches the
shot speed earlier, so check that the robot still stops before the enemy area. If it goes over the line, raise
`shot_area_margin` in `config/real_robot.yaml`.
