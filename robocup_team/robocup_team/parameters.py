"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: All the numbers used by the team, in one place (the Python counterpart
         of a C/C++ header file). The code never writes a number into a function
         call; it uses the names defined here. Lengths are in m, times in s,
         speeds in m/s, angles in rad. Coordinates are in the TEAM FRAME: our goal
         is at x = -3, the enemy goal at x = +3.
"""
import math

# ============================================================ robot and ball
# from robocup_sim/include/robocup_sim/field.h
ROBOT_RADIUS = 0.16495
BALL_RADIUS = 0.05
WHEEL_RADIUS = 0.036
WHEEL_SEPARATION = 0.26
MAX_WHEEL_SPEED = 20.0                                         # rad/s
MAX_LINEAR_SPEED = MAX_WHEEL_SPEED * WHEEL_RADIUS              # 0.72 m/s
MAX_ANGULAR_SPEED = 2.0 * MAX_LINEAR_SPEED / WHEEL_SEPARATION  # 5.5 rad/s
ROBOT_BALL_CONTACT_DISTANCE = ROBOT_RADIUS + BALL_RADIUS       # centre to centre

# ===================================== field (used when field.yaml is missing)
FIELD_HALF_LENGTH = 3.0
FIELD_HALF_WIDTH = 2.5
FIELD_CORNER_SUM = 4.8                  # the cut corners: |x| + |y| <= 4.8
GOAL_HALF_WIDTH = 0.6
OWN_PENALTY_AREA = (-3.0, -1.0, -2.0, 1.0)      # x_min, y_min, x_max, y_max
BALL_AFTER_CONCEDING = (-0.5, 0.0)
RED_ROBOTS = ['red_1', 'red_2', 'red_3']
BLUE_ROBOTS = ['blue_1', 'blue_2', 'blue_3']

# ============================================================== world model
TELEPORT_DISTANCE = 0.4         # a bigger jump between two poses is a reset by the referee
SAME_STEP_TIME = 1e-4           # two poses closer in time come from the same simulation step
MIN_VELOCITY_TIME = 1e-3        # shortest time used for a finite difference
POSE_HISTORY_LENGTH = 50
ROBOT_VELOCITY_WINDOW = 0.08    # finite difference over this time window
ROBOT_VELOCITY_FILTER_GAIN = 0.5
BALL_VELOCITY_WINDOW = 0.06
BALL_VELOCITY_FILTER_GAIN = 0.6

# ============================================================== controllers
GOTO_TURN_GAIN = 5.0            # w = gain * heading error
GOTO_SLOW_RADIUS = 0.25         # start slowing down this far from the target
GOTO_TOLERANCE = 0.02           # target reached
TURN_GAIN = 5.0
TURN_TOLERANCE = 0.03           # heading reached
PASS_THROUGH_SLOW_RADIUS = 0.05     # for way-points the robot drives through
NO_TOLERANCE = 0.0

# ============================================================ safety filter
ROBOT_STOP_DISTANCE = 0.36      # centre distance at which we never move towards a robot
ROBOT_INFLUENCE_DISTANCE = 0.9  # robots further away are ignored
ROBOT_APPROACH_GAIN = 2.0       # allowed approach speed = gain * (distance - stop distance)
AVOID_DISTANCE = 1.2            # m, a robot closer than this in our way bends the steering target ...
AVOID_WIDTH = 0.6               # m, ... if it is this close to our straight line ...
AVOID_CLEARANCE = 0.65          # m, ... towards a pass point this far beside it
AVOID_IGNORE_NEAR_BALL = 0.0     # m, robots this close to the ball are not avoided (ball fight)
AVOID_CLOSE = 0.6               # m, closer than this (centre distance): first turn away to the side
OBSTACLE_TIMEOUT = 1.0          # s, a body not seen for this long is no obstacle any more
OBSTACLE_MAX_HEIGHT = 0.5       # m, bodies higher than this (e.g. the probe in a hand) are no obstacle
FREEZE_DISTANCE = 0.62          # an enemy closer than this ...
FREEZE_ENEMY_SPEED = 0.12       # ... coming at us faster than this makes us stand still
MOVING_AWAY_SPEED = 0.05        # unless we already move away faster than this
AREA_MARGIN = 0.05              # distance kept from a forbidden penalty area
SHOT_AREA_MARGIN = 0.012        # the same while the attacker pushes the ball (shot power)
AREA_BRAKE_DECELERATION = 8.0   # braking assumed by the area barrier
AREA_INFLUENCE_DISTANCE = 0.4   # the area barrier acts closer than this
LOOP_LATENCY = 0.03             # delay of pose + control loop, added to the margin
ESCAPE_THRESHOLD = 0.012        # deeper inside the margin than this: drive out
ESCAPE_SPEED = 0.3
ESCAPE_TURN_GAIN = 5.0
WALL_MARGIN = 0.01
WALL_INFLUENCE_DISTANCE = 0.3
WALL_APPROACH_GAIN = 3.0
WALL_MIN_APPROACH_SPEED = 0.05
SMALL_NUMBER = 1e-6

# =================================================================== driver
MAX_ACCELERATION = 4.0          # speeding up
MAX_DECELERATION = 9.0          # slowing down
MAX_ANGULAR_ACCELERATION = 30.0

# ====================================================== stuck detection
STUCK_COMMAND_SPEED = 0.15      # we ask for at least this speed ...
STUCK_ACTUAL_SPEED = 0.06       # ... but move slower than this (above the speed noise)
STUCK_TIME = 1.2                # ... for this long: we are stuck
BACK_OFF_TIME = 0.6
BACK_OFF_SPEED = 0.25
BACK_OFF_TURN_SPEED = 1.0

# ======================================================= path planning
PATH_CLEARANCE = ROBOT_RADIUS + 0.05    # robot centre distance kept from an area
PATH_CORNER_PAD = 0.03                  # corners of the path are this far out
CORNER_WALL_MARGIN = 0.5 * ROBOT_RADIUS
FIELD_CLAMP_STEPS = 3                   # steps used to move a point into the field

# ======================================================== team rule
FIELD_THIRD_X = 1.0             # the thirds of the field are split at x = -1 and x = +1
CROWD_DISTANCE = 1.0            # all three of us closer than this: crowded
MAKE_ROOM_DISTANCE = 0.5        # the robot furthest from the ball backs away this far
MAKE_ROOM_TIME = 1.0            # for at most this long
CROWD_RULE_REST_TIME = 3.0      # then the rule rests
MAKE_ROOM_SLOW_RADIUS = 0.1
MAKE_ROOM_WALL_MARGIN = ROBOT_RADIUS + 0.05

# ========================================================== attacker (A)
BALL_LOOKAHEAD_TIME = 0.3       # aim at where the ball will be after this time
PREDICTION_WALL_MARGIN = 0.06
SHOOT_ZONE_MIN_X = 1.2          # in front of their area: shoot at the goal ...
SHOOT_ZONE_HALF_WIDTH = 0.5
SHOOTING_SPOT = (1.5, 0.0)      # ... otherwise push the ball to this spot first
BEHIND_BALL_DISTANCE = 0.28     # where the attacker lines up behind the ball
PUSH_START_BEHIND = ROBOT_BALL_CONTACT_DISTANCE - 0.04
PUSH_START_SIDE = 0.08          # start pushing within 8 cm of the line ...
PUSH_START_HEADING = 0.45       # ... and 25 degrees of the direction
PUSH_START_DISTANCE = ROBOT_BALL_CONTACT_DISTANCE + 0.3
PUSH_STOP_BEHIND = 0.1          # stop pushing when we are not behind the ball any more,
PUSH_STOP_SIDE = 0.15           # more than 15 cm off the line,
PUSH_STOP_DISTANCE = ROBOT_BALL_CONTACT_DISTANCE + 0.35   # or too far from it
PUSH_AIM_AHEAD = 0.3            # while pushing, steer at a point this far past the ball
PUSH_TURN_GAIN = 6.0
PUSH_SPEED_EXPONENT = 4         # v = v_max * cos(heading error) ^ 4
DRIBBLE_SPEED = 0.45            # pushing towards the shooting spot; full speed only for the shot
AIM_AT_KEEPER_SIDE = True       # shoot at the side the enemy keeper does not cover (ROS parameter aim_side)
AIM_SIDE_Y = 0.3                # aim this far beside the goal centre
AIM_SIDE_HYSTERESIS = 0.1       # the keeper must be this far past the middle to change the side
KEEPER_SEARCH_DISTANCE = 1.2    # an enemy this close to their goal centre is their keeper
STANDOFF_TIME = 1.0             # stuck next to the ball this long: stand-off
STANDOFF_BALL_DISTANCE = ROBOT_BALL_CONTACT_DISTANCE + 0.3
STANDOFF_MAX_MOVE = 0.05        # "not moving": less than 5 cm in STANDOFF_TIME
STANDOFF_MAX_TURN = math.radians(20)  # ... and turned less than this (turning on the spot is no stand-off)
BACK_OFF_DISTANCE = 0.2         # break a stand-off: back off 20 cm ...
BACK_OFF_DURATION = 0.8         # ... for at most 0.8 s ...
BACK_OFF_TOLERANCE = 0.03
BACK_OFF_SLOW_RADIUS = 0.1
SIDE_PUSH_ANGLE = math.radians(60.0)    # ... then push the ball 60 degrees to the side ...
SIDE_PUSH_DURATION = 2.0        # ... for 2 s
SIDE_PUSH_MIN_FORWARD = -0.2    # a side push may not point backwards more than this (x component)
WRONG_SIDE_LIMIT = 0.1          # less than this behind the ball: wrong side
AROUND_SIDE_OFFSET = 0.4        # going around: point 0.4 m beside the ball ...
AROUND_BACK_OFFSET = 0.2        # ... and 0.2 m back
AROUND_WALL_MARGIN = ROBOT_RADIUS + 0.02
ALIGN_TOLERANCE = 0.05
ALIGN_SLOW_RADIUS = 0.2
WAIT_BEHIND_BALL = 0.45         # ball in an area: wait this far behind it ...
WAIT_AREA_GAP = ROBOT_RADIUS + 0.15     # ... with 15 cm of space to the area
WAIT_TOLERANCE = 0.06
BALL_IN_AREA_MARGIN = 0.05
MATCH_LENGTH = 300.0            # 5 minutes
LATE_GAME_TIME = 60.0           # the last minute
PROTECT_X = -0.3                # protecting a lead: wait just behind the middle line
PROTECT_MAX_Y = 1.5
RETREAT_START_SPEED = 0.15      # ball rolls towards our goal faster than this: retreat
RETREAT_STOP_SPEED = 0.05
RETREAT_START_MARGIN = 0.1
RETREAT_DONE_MARGIN = 0.3       # retreat ends 0.3 m goal-side of the ball
RETREAT_BEHIND_BALL = 0.5
RETREAT_BESIDE_BALL = 0.6
RETREAT_MIDDLE_X = -0.3
RETREAT_MIN_X = -1.6            # never into our area
RETREAT_MAX_Y = 2.0
RETREAT_WALL_MARGIN = ROBOT_RADIUS + 0.05
RETREAT_SLOW_RADIUS = 0.1

# ========================================================= goalkeeper (B)
KEEPER_HOME_OFFSET = 0.3        # HOME at x = goal line + 0.3 = -2.7
KEEPER_HOME_MAX_Y = 0.45        # HOME copies the ball's y, at most 0.45 m
KEEPER_BLOCK_GAP = 0.035        # BLOCK: keeper edge 3.5 cm from the goal line (x = -2.80)
KEEPER_POST_OVERLAP = 0.05      # BLOCK y limit: the keeper still covers the post
DEEP_FRACTION = 5               # BLOCK in the last fifth of the field
ENEMY_HAS_BALL_DISTANCE = 0.6   # an enemy closer to the ball than this "has" it
CHARGE_HYSTERESIS = 0.1         # start charging at x < -1.0, stop at x > -0.9
CLEAR_ANGLE = math.radians(45.0)    # clear the ball 45 degrees to the nearest side line
CLEAR_AIM_OFFSET = 0.15         # aim this far behind the ball centre
MIN_TOWARDS_GOAL = 0.1          # a direction needs this much -x to point at our goal
BLOCK_BALL_MARGIN = 0.1
OWN_GOAL_MARGIN = 0.1           # extra width of the goal for the own-goal check
OWN_GOAL_DIRECTION_LIMIT = 0.02
AROUND_BALL_CLEARANCE = 0.15
BALL_ON_PATH_MARGIN = 0.05
CHARGE_SLOW_RADIUS = 0.01       # charge at full speed until the ball
KEEPER_TOLERANCE = 0.04
KEEPER_SLOW_RADIUS = 0.2

# =========================================================== defender (C)
DEFENDER_LINE_GAP = 0.15        # line = front edge of our area + radius + 15 cm
STEP_UP_BEHIND_BALL = 0.8       # ball in the middle third: 0.8 m behind it
STEP_UP_MAX_X = -0.3
BALL_BEHIND_LINE_MARGIN = 0.2
BESIDE_BALL_DISTANCE = 0.6      # ball behind our line: stand 0.6 m beside it
ATTACKER_LINE_GAP = 0.5         # stay 0.5 m off the line ball -> our attacker
MIN_LINE_SLOPE = 0.3
DEFENDER_MAX_Y = 1.8
DEFENDER_WALL_MARGIN = ROBOT_RADIUS + 0.05
DEFENDER_TOLERANCE = 0.06
DEFENDER_SLOW_RADIUS = 0.3

# ================================================================== node
CONTROL_RATE = 50.0             # Hz
# topic names ({name} / {robot} are replaced by the robot name); on the real
# field set them with the ROS parameters pose_topic, ball_topic, command_topic
DEFAULT_POSE_TOPIC = '/model/{name}/pose'
DEFAULT_BALL_TOPIC = '/model/ball/pose'
DEFAULT_COMMAND_TOPIC = '/{robot}/wheel_velocity_controller/commands'
DEFAULT_POSE_TIMEOUT = 0.0        # s, stop if our own pose is older (0 = off, simulation)
DEFAULT_COMMAND_TYPE = 'wheels'     # 'wheels' (Float64MultiArray, simulation) or 'twist' (cmd_vel, real robots)
# pose type: 'pose' (geometry_msgs/Pose), 'posestamped' (geometry_msgs/PoseStamped)
# or 'mocap' (the lab's motion capture: one topic for all rigid bodies)
DEFAULT_POSE_TYPE = 'pose'
DEFAULT_MOCAP_TOPIC = '/mocap/rigid_bodies'
DEFAULT_BALL_NAME = 'ball'      # name of the ball's rigid body in the motion capture system
DEFAULT_BALL_SOURCE = 'rigid_body'  # 'rigid_body' (ball_name) or 'markers' (an unlabeled marker)
DEFAULT_MARKERS_TOPIC = '/mocap/markers'
BALL_MARKER_MIN_Z = -0.02       # the ball marker lies at ball height (measured: 0.043 m) ...
BALL_MARKER_MAX_Z = 0.15        # ... so markers higher than this are not the ball
BALL_MARKER_ROBOT_GAP = ROBOT_RADIUS    # a marker this close to a robot centre belongs to the robot
MOCAP_RETRY_PERIOD = 1.0        # s, look for the motion capture topic again after this time
# camera frame -> field frame (centre spot origin, x towards the blue goal);
# all zero when the camera system already uses the field frame
DEFAULT_FRAME_ORIGIN_X = 0.0    # field centre in camera coordinates (m)
DEFAULT_FRAME_ORIGIN_Y = 0.0
DEFAULT_FRAME_ROTATION = 0.0    # direction of the field x axis in camera coordinates (rad)
MAX_CONTROL_PERIOD = 0.1        # longer gaps (pauses) are cut to this
LOG_EVERY_TICKS = 100

# ---------------------------------------------------- lean attacker (role L, real robots)
LEAN_SPEED = 0.25               # m/s, driving to the ball
LEAN_PUSH_SPEED = 0.2           # m/s, pushing the ball
LEAN_SHOT_SPEED = 0.5           # m/s, pushing straight at the goal near the enemy area (Create max 0.5)
LEAN_SHOT_ZONE = 0.8            # m, speeding up starts this far before the enemy penalty area
LEAN_SHOT_ANGLE = math.radians(25)  # heading error at which the speed-up has faded out
LEAN_BEHIND_DISTANCE = 0.35     # m, carrot this far behind the ball (robot centre)
LEAN_THROUGH_DISTANCE = 0.3     # m, carrot this far beyond the ball while pushing
LEAN_LINE_WIDTH = 0.2           # m, "on the push line" fades out over this side distance
LEAN_AROUND_DISTANCE = 0.4      # m, side distance when passing the ball
LEAN_CARROT_SMOOTHING = 0.15    # per control step (50 Hz): carrot follows its target in ~0.15 s
LEAN_TURN_GAIN = 3.0            # w = gain * heading error (times turn_scale on the real robot)
LEAN_WAIT_GAP = 0.25            # m, distance kept to a penalty area / wall
LEAN_OVERSTEER = -0.5           # pushing: heading = ball direction + this * drift angle (offline tests)
LEAN_OVERSTEER_LIMIT = math.radians(40)    # larger drift: no correction (not behind the ball)
LEAN_WALL_DISTANCE = 0.25       # m, ball closer to a wall: push it away from the wall
LEAN_SPOT_GAP = 0.5             # S: shooting spot this far in front of the enemy penalty area
LEAN_SPOT_RADIUS = 0.3          # S: ball this close to the spot: shoot at the goal
LEAN_INTERCEPT_TIME = 1.5       # s, I: predict the ball at most this far ahead
LEAN_RETREAT_LINE = -0.3        # m, R: run back only when the ball is behind this x (our half)
LEAN_ENEMY_BALL_DISTANCE = 0.6  # m, R: an enemy this close to the ball (and closer than us) has it
LEAN_SHADOW_DISTANCE = 0.6      # m, R: stand this far from the ball towards our goal

# ---------------------------------------------------- base roles K / D (teammates, real robots)
BASE_SPEED = 0.25               # m/s
BASE_TURN_GAIN = 3.0            # w = gain * heading error (times turn_scale on the real robot)
BASE_ARRIVED_DISTANCE = 0.08    # m, at the target: only turn to the ball
BASE_KEEPER_GAP = 0.3           # m, keeper HOME in front of our goal line
BASE_KEEPER_AREA_GAP = 0.4      # m, keeper HOME in front of our area when no robot may be in it
BASE_DEFENDER_GAP = 0.3         # m, defender HOME in front of our penalty area

# ---------------------------------------------------- zone teamwork (roles Z, D)
ZONE_LOW = -0.3                 # m, ball behind this x: the defender takes over the ball
ZONE_HIGH = 0.3                 # m, ball beyond this x: the attacker takes over (in between: no change)
ZONE_BLEND = 0.04               # per control step (50 Hz): handover takes ~0.5 s
ZONE_SUPPORT_AHEAD = -0.15      # m, attacker support point along x from the ball (negative: slightly behind)
ZONE_READY_AHEAD = 0.2          # m, handover only if the attacker is at most this far ahead of the ball
ZONE_FORCE_HANDOVER = 0.8       # m, ... or the ball is this far beyond ZONE_HIGH
ZONE_SUPPORT_SIDE = 0.6         # m, ... and this far to the side (towards the field middle)
ZONE_DEFENDER_GAP = 0.3         # m, defender support point in front of our penalty area
ZONE_STEP_BACK = 0.9            # m, after a handover the defender backs off this far behind the ball ...
ZONE_STEP_SIDE = 0.8            # m, ... and this far to the side away from the attacker
ZONE_ARRIVED_DISTANCE = 0.08    # m, at the support point: only face the ball
ZONE_TURN_GAIN = 3.0            # turning towards the ball at the support point

# ---- blocking defender (role D, defender.py)
BLOCK_SPEED = 0.5               # m/s, driving to the block point (Create 1 maximum)
BLOCK_LINE_X = 0.3              # m, only block when the ball is behind this x (= ZONE_HIGH)
BLOCK_ENEMY_DISTANCE = 0.5      # m, an enemy this close to the ball has it
BLOCK_GOAL_WEIGHT = 0.75        # attack line: 0 = line enemy -> ball, 1 = line ball -> our goal
BLOCK_MIN_GAP = 0.4             # m, closest block point in front of the ball
BLOCK_STEP = 0.05               # m, step of the search along the attack line
BLOCK_BALL_SPEED = 0.25         # m/s, the ball is expected to move at least this fast
BLOCK_TIME_RESERVE = 0.4        # s, be this much earlier than the ball (delay, turning)
BLOCK_BLEND = 0.1               # per control step (50 Hz): change zone play <-> block in ~0.2 s
BLOCK_HOLD_GAP = 0.22           # m, already this far in front of the ball: keep that distance, only move sideways
BLOCK_AWAY_DIRECTION = 0.3      # x part of the direction enemy -> ball above which the ball leaves our goal
BLOCK_ACROSS_DISTANCE = 0.5     # m, closer to the block point: stand across the attack line
BLOCK_SIDE_GAIN = 3.0           # 1/s, speed along the blocking line per m of error
BLOCK_STILL_SPEED = 0.08        # m/s, slower than this the ball lies still
BLOCK_PATIENCE = 3.0            # s, ball still for this long while we block: play it ...
BLOCK_PLAY_TIME = 2.0           # s, ... for this long

# ---- goalkeeper (role K, keeper.py)
KEEPER_SPEED = 0.5              # m/s, on its line (Create 1 maximum)
KEEPER_GOAL_GAP = 0.3           # m, line in front of the goal line (goalkeeper may be in our area)
KEEPER_AREA_GAP = 0.4           # m, line in front of our area (no robot may be in it)
KEEPER_POST_REACH = 0.1         # m, stays this far inside the posts
KEEPER_SHOT_SPEED = 0.2         # m/s, ball faster than this towards our goal: meet it on the line
KEEPER_CLEAR_SPEED = 0.25       # m/s, a slower ball in our area is pushed out (only if we may be in it)
KEEPER_CLEAR_AHEAD = 0.3        # m, ... driving at it only if it is this far in front of us (room to push)
KEEPER_SWEEP_PAST = 0.3         # m, a ball beside us on the line: drive this far past it along the line
KEEPER_LINE_DISTANCE = 0.25     # m, further from the line: drive back to it normally
KEEPER_BACK_DISTANCE = 0.08     # m, ... until it is this close to its point
KEEPER_SIDE_GAIN = 3.0          # 1/s, speed along the line per m of error
KEEPER_TURN_GAIN = 3.0          # turning onto the direction of the line
KEEPER_SMOOTHING = 0.3          # per control step: smooths the target (ball noise)
KEEPER_BALL_TIMEOUT = 0.5       # s, ball not seen for longer (hidden by a robot): hold the line, no clearing

# ---- zone attacker with a real shot (role Z2, team_zones.py)
SHOOTER_PUSH_BOOST = 2.0        # push with full weight although the ball touches the robot
SHOOTER_SHOT_ZONE = 1.2         # m, speeding up starts this far before the enemy penalty area
SHOOTER_SHOT_ANGLE = math.radians(60)   # heading error at which the speed-up has faded out

# ---- defender v6: turning across the attack line, guard point, midfield
BLOCK_ALIGN_DISTANCE = 0.2      # m, this close to the block point the robot starts to turn across the line
GUARD_GAP = 1.3                 # m, guard point in front of our area while the attacker plays the ball
GUARD_ENEMY_DISTANCE = 1.0      # m, enemy this close to the ball: stay on the line ball -> our goal
TEAMMATE_TIMEOUT = 1.0          # s, attacker not seen for this long: play without it
BLOCK_ADVANCE_SPEED = 0.05      # m/s, midfield: a ball faster than this towards our goal is an attack ...
BLOCK_ADVANCE_TIME = 0.8        # s, ... and stays one for this long
