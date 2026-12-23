"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: The ROS 2 node of one player; one node runs per robot:
             ros2 run robocup_team player --ros-args -p robot:=red_2 -p role:=A
                 -p use_sim_time:=true
         Subscribes: the pose of every robot and of the ball (geometry_msgs/Pose
                     or PoseStamped; simulation: /model/<name>/pose),
                     /referee/score (std_msgs/Int32MultiArray)
         Publishes:  the wheel speeds (std_msgs/Float64MultiArray, [left, right]
                     in rad/s; simulation: /<robot>/wheel_velocity_controller/commands),
                     /<robot>/mode (std_msgs/String, what the robot is doing)
         For the real field the topic names, the message type, the field file
         and the camera -> field transform are ROS parameters
         (config/real_robot.yaml).
         All decisions are made by the Player class (player.py), which has no
         ROS code in it.
"""
import math
import os
import time

import rclpy
import rclpy.executors
from rclpy.executors import ExternalShutdownException
import yaml
from geometry_msgs.msg import Pose, PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, Int32MultiArray, String

from .field import Field
from .motion import speeds_from_wheels
from . import fast_mocap
from .geom import wrap_angle
from .mocap import message_class, topic_type, tracked_bodies, unlabeled_markers
from .parameters import (AIM_AT_KEEPER_SIDE, AREA_BRAKE_DECELERATION, DEFAULT_BALL_TOPIC,
                         DEFAULT_COMMAND_TOPIC, DEFAULT_FRAME_ORIGIN_X, DEFAULT_FRAME_ORIGIN_Y,
                         DEFAULT_FRAME_ROTATION, DEFAULT_POSE_TOPIC, DEFAULT_POSE_TYPE, AREA_MARGIN,
                         DEFAULT_BALL_NAME, DEFAULT_MOCAP_TOPIC, MOCAP_RETRY_PERIOD,
                         BALL_MARKER_MAX_Z, BALL_MARKER_MIN_Z, BALL_MARKER_ROBOT_GAP,
                         DEFAULT_BALL_SOURCE, DEFAULT_MARKERS_TOPIC, DEFAULT_COMMAND_TYPE, DEFAULT_POSE_TIMEOUT,
                         OBSTACLE_MAX_HEIGHT,
                         MAX_LINEAR_SPEED,
                         MAX_ANGULAR_ACCELERATION, MAX_ANGULAR_SPEED, LEAN_SPEED, LEAN_PUSH_SPEED,
                         LEAN_SHOT_SPEED, BASE_SPEED, BLOCK_SPEED, KEEPER_SPEED,
                         BLUE_ROBOTS, CONTROL_RATE,
                         KEEPER_HOME_OFFSET, LOG_EVERY_TICKS, LOOP_LATENCY, MAX_ACCELERATION,
                         MAX_CONTROL_PERIOD, MAX_DECELERATION, RED_ROBOTS, ROBOT_STOP_DISTANCE,
                         SHOT_AREA_MARGIN)
from .player import Player

# the test opponent (roles pro_A, pro_B, pro_C) is optional: if the testing
# folder is removed, the node still works with the roles A, B and C
try:
    from .testing import opponents  # noqa: F401
except ImportError:
    opponents = None

NANOSECONDS_PER_SECOND = 1e9
MIN_DECISION_PERIOD = 0.007  # s, at most ~140 decisions per second
LOG_PERIOD = 2.0            # s, status line in the log
BALL_MAX_JUMP = 0.4         # m, the ball cannot move further between two camera frames ...
BALL_LOST_TIME = 1.0        # s, ... unless it was not seen for this long
BLIND_CLEAR_DISTANCE = 0.8  # m, other robots must be further away to drive on blind
BLIND_AREA_DISTANCE = 0.6   # m, ... and our centre this far from a forbidden penalty area
ATTACKER_ROLES = ('A', 'L', 'S', 'I', 'R', 'Z', 'Z2')   # roles that use attacker_max_command_speed
STOP_REPEAT = 3          # stop commands sent at the end (one may get lost)
QUEUE_DEPTH = 10
LATCHED_QUEUE_DEPTH = 1
DEFAULT_ROBOT = 'red_2'
DEFAULT_ROLE = 'A'


def yaw_of(quaternion):
    """
    Summary: Heading (yaw) of a quaternion.
    Input: geometry_msgs/Quaternion
    Output: yaw in rad
    Additional info: the robots only turn about the z axis.
    """
    sine_part = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosine_part = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(sine_part, cosine_part)


def default_field_file():
    """
    Summary: Path of robocup_sim/config/field.yaml.
    Input: -
    Output: the path, or '' if robocup_sim is not installed
    Additional info: without the file the built-in field numbers are used.
    """
    path = ''
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('robocup_sim'), 'config', 'field.yaml')
    except Exception:
        path = ''
    return path


class PlayerNode(Node):
    """
    Summary: ROS 2 wrapper around one Player.
    Additional info: members player, command_publisher, mode_publisher,
                     period, last_time, tick_count.
    """

    def __init__(self):
        """
        Summary: Reads the ROS parameters, builds the player, creates the
                 subscriptions, publishers and the control timer.
        Input: -
        Output: -
        Additional info: ROS parameters: robot, role, team, field_file, rate,
                         pose_topic, ball_topic, command_topic, pose_type,
                         mocap_topic, mocap_message_type, ball_name, ball_source,
                         markers_topic, command_type, max_command_speed,
                         frame_origin_x, frame_origin_y, frame_rotation,
                         red_robots, blue_robots (comma separated names),
                         a_max, a_brake, max_turn, turn_acceleration, turn_scale, keeper_offset, aim_side, area_margin,
                         shot_area_margin, latency, stop_distance,
                         area_deceleration (defaults in parameters.py).
        """
        super().__init__('player')
        robot = self.declare_parameter('robot', DEFAULT_ROBOT).value
        role = self.declare_parameter('role', DEFAULT_ROLE).value
        team = self.declare_parameter('team', '').value
        if not team:
            team = 'blue' if robot.startswith('blue') else 'red'
        field_file = self.declare_parameter('field_file', '').value or default_field_file()
        rate = self.declare_parameter('rate', CONTROL_RATE).value
        pose_topic = self.declare_parameter('pose_topic', DEFAULT_POSE_TOPIC).value
        ball_topic = self.declare_parameter('ball_topic', DEFAULT_BALL_TOPIC).value
        command_topic = self.declare_parameter('command_topic', DEFAULT_COMMAND_TOPIC).value
        # launch argument command_topic:=... (a robot with another driver, e.g. a Kobuki)
        command_topic_override = self.declare_parameter('command_topic_override', '').value
        if command_topic_override:
            command_topic = command_topic_override
        # 'wheels': Float64MultiArray [left, right] rad/s (simulation);
        # 'twist': geometry_msgs/Twist, linear.x m/s and angular.z rad/s (real robots, cmd_vel)
        self.command_type = self.declare_parameter('command_type', DEFAULT_COMMAND_TYPE).value
        self.max_command_speed = self.declare_parameter('max_command_speed', MAX_LINEAR_SPEED).value
        # the attacker runs on a faster robot: its own limit (0 = same as the others)
        attacker_max_speed = self.declare_parameter('attacker_max_command_speed', 0.0).value
        if role in ATTACKER_ROLES and attacker_max_speed > 0.0:
            self.max_command_speed = attacker_max_speed
        pose_type = self.declare_parameter('pose_type', DEFAULT_POSE_TYPE).value
        self.mocap_topic = self.declare_parameter('mocap_topic', DEFAULT_MOCAP_TOPIC).value
        self.mocap_message_type = self.declare_parameter('mocap_message_type', '').value
        self.ball_name = self.declare_parameter('ball_name', DEFAULT_BALL_NAME).value
        self.ball_source = self.declare_parameter('ball_source', DEFAULT_BALL_SOURCE).value
        self.markers_topic = self.declare_parameter('markers_topic', DEFAULT_MARKERS_TOPIC).value
        self.markers_subscribed = False
        self.robot_positions = {}           # last field-frame position of every robot (for the ball search)
        self.last_ball = None               # last field-frame position of the ball
        # camera frame -> field frame
        self.frame_origin_x = self.declare_parameter('frame_origin_x', DEFAULT_FRAME_ORIGIN_X).value
        self.frame_origin_y = self.declare_parameter('frame_origin_y', DEFAULT_FRAME_ORIGIN_Y).value
        self.frame_rotation = self.declare_parameter('frame_rotation', DEFAULT_FRAME_ROTATION).value
        parameters = {
            'a_max': self.declare_parameter('a_max', MAX_ACCELERATION).value,
            'a_brake': self.declare_parameter('a_brake', MAX_DECELERATION).value,
            'max_turn': self.declare_parameter('max_turn', MAX_ANGULAR_SPEED).value,
            'turn_acceleration': self.declare_parameter('turn_acceleration', MAX_ANGULAR_ACCELERATION).value,
            'turn_scale': self.declare_parameter('turn_scale', 1.0).value,
            'predict_time': self.declare_parameter('predict_time', 0.0).value,
            'lean_speed': self.declare_parameter('lean_speed', LEAN_SPEED).value,
            'lean_push_speed': self.declare_parameter('lean_push_speed', LEAN_PUSH_SPEED).value,
            'lean_shot_speed': self.declare_parameter('lean_shot_speed', LEAN_SHOT_SPEED).value,
            'base_speed': self.declare_parameter('base_speed', BASE_SPEED).value,
            'block_speed': self.declare_parameter('block_speed', BLOCK_SPEED).value,
            'keeper_in_area': self.declare_parameter('keeper_in_area', False).value,
            'keeper_speed': self.declare_parameter('keeper_speed', KEEPER_SPEED).value,
            'empty_areas': self.declare_parameter('empty_areas', False).value,
            'avoid_robots': self.declare_parameter('avoid_robots', True).value,
            # zone teamwork: motion capture names of our attacker and defender
            'attacker_robot': self.declare_parameter('attacker_robot', '').value,
            'defender_robot': self.declare_parameter('defender_robot', '').value,
            'keeper_offset': self.declare_parameter('keeper_offset', KEEPER_HOME_OFFSET).value,
            'aim_side': self.declare_parameter('aim_side', AIM_AT_KEEPER_SIDE).value,
            'safety': {
                'area_margin': self.declare_parameter('area_margin', AREA_MARGIN).value,
                'shot_area_margin': self.declare_parameter('shot_area_margin', SHOT_AREA_MARGIN).value,
                'latency': self.declare_parameter('latency', LOOP_LATENCY).value,
                'stop_distance': self.declare_parameter('stop_distance', ROBOT_STOP_DISTANCE).value,
                'area_deceleration': self.declare_parameter('area_deceleration',
                                                            AREA_BRAKE_DECELERATION).value,
                'freeze': self.declare_parameter('freeze_on_enemy', True).value,
            },
        }
        # the attacker robot (Kobuki) is larger and faster than the others:
        # it keeps this much more distance to the penalty areas
        attacker_area_extra = self.declare_parameter('attacker_area_extra', 0.0).value
        if role in ATTACKER_ROLES:
            parameters['safety']['area_margin'] += attacker_area_extra
            parameters['safety']['shot_area_margin'] += attacker_area_extra
        # the attacker robot reacts much later (measured ~0.7 s from command to
        # seen motion): softer turning and a longer brake distance for it
        attacker_turn_scale = self.declare_parameter('attacker_turn_scale', 0.0).value
        attacker_max_turn = self.declare_parameter('attacker_max_turn', 0.0).value
        attacker_latency = self.declare_parameter('attacker_latency', 0.0).value
        if role in ATTACKER_ROLES:
            if attacker_turn_scale > 0.0:
                parameters['turn_scale'] = attacker_turn_scale
            if attacker_max_turn > 0.0:
                parameters['max_turn'] = attacker_max_turn
            if attacker_latency > 0.0:
                parameters['safety']['latency'] = attacker_latency

        # field and robot names from field.yaml (or the built-in ones)
        teams = {'red': RED_ROBOTS, 'blue': BLUE_ROBOTS}
        field = Field()
        if field_file and os.path.exists(field_file):
            field = Field.from_yaml(field_file)
            with open(field_file) as yaml_file:
                field_parameters = yaml.safe_load(yaml_file)['/**']['ros__parameters']
            teams = {'red': field_parameters['red'].get('robots') or [],
                     'blue': field_parameters['blue'].get('robots') or []}
            self.get_logger().info(f'field read from {field_file}')
        else:
            self.get_logger().warn('field.yaml not found, using the built-in field numbers')
        # rule change: smaller penalty areas than in the field file
        area_depth_scale = self.declare_parameter('area_depth_scale', 1.0).value
        area_width_scale = self.declare_parameter('area_width_scale', 1.0).value
        field.scale_penalty_areas(area_depth_scale, area_width_scale)
        field.set_goal_width(self.declare_parameter('goal_width', 0.0).value)
        area = field.own_penalty_area
        self.get_logger().info(f'penalty area: {area.x_max - area.x_min:.2f} m deep, '
                               f'{area.y_max - area.y_min:.2f} m wide, goal {2.0 * field.goal_half_width:.2f} m wide')
        # the robots of a game can be given at the start (they change from game
        # to game): red_robots / blue_robots, comma separated; they replace the
        # names of the field file
        for team_name in ('red', 'blue'):
            names = self.declare_parameter(f'{team_name}_robots', '').value
            if names:
                teams[team_name] = [name.strip() for name in names.split(',') if name.strip()]
        if robot not in teams[team]:
            teams[team] = teams[team] + [robot]
        self.get_logger().info(f"red: {', '.join(teams['red'])}   blue: {', '.join(teams['blue'])}")
        enemy_team = 'blue' if team == 'red' else 'red'
        teammates = [name for name in teams[team] if name != robot]
        self.player = Player(field, team, robot, teammates, teams[enemy_team], role, parameters)

        # inputs: all poses and the score (the score is latched by the referee)
        self.robot_names = set(teams['red'] + teams['blue'])
        self.field = field
        self.mocap_timer = None
        self.ball_candidates = 0
        # debug log: one CSV line per control step in ~/robocup_logs (on the
        # Pi's own disk, no network load), to analyse a test afterwards
        self.debug_file = None
        if self.declare_parameter('debug_log', False).value:
            self.debug_file = open_debug_log(robot)
            self.get_logger().info(f'debug log: {self.debug_file.name}')
        self.mocap_delay = None              # wall clock now - camera time stamp (needs synced clocks)
        self.body_positions = {}            # field positions of ALL rigid bodies (ball filter)
        self.last_ball_time = -1.0e9
        # watchdog: no new own pose for pose_timeout -> stop (the camera data
        # reach the robot over WiFi and can stall)
        self.my_name = robot
        self.pose_timeout = self.declare_parameter('pose_timeout', DEFAULT_POSE_TIMEOUT).value
        # up to blind_time without a new pose the robot keeps driving, if no
        # other robot is within BLIND_CLEAR_DISTANCE (needs predict_time > 0)
        self.blind_time = self.declare_parameter('blind_time', 0.0).value
        # read the motion capture bytes directly (much faster on the Raspberry Pi)
        self.fast_mocap = self.declare_parameter('fast_mocap', False).value
        self.mocap_names = self.robot_names | {self.ball_name}
        self.last_own_pose_time = None
        self.own_pose_count = 0
        self.longest_pose_gap = 0.0
        if pose_type == 'mocap':
            # one motion capture topic for all bodies; its type is looked up
            # on the running system, so wait until the topic is there
            self.mocap_timer = self.create_timer(MOCAP_RETRY_PERIOD, self.subscribe_mocap)
        else:
            pose_message = PoseStamped if pose_type == 'posestamped' else Pose
            for name in teams['red'] + teams['blue']:
                self.create_subscription(pose_message, pose_topic.format(name=name),
                                         lambda message, robot_name=name: self.on_pose(robot_name, message),
                                         qos_profile_sensor_data)
            self.create_subscription(pose_message, ball_topic,
                                     lambda message: self.on_pose('ball', message), qos_profile_sensor_data)
        latched = QoSProfile(depth=LATCHED_QUEUE_DEPTH, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Int32MultiArray, '/referee/score', self.on_score, latched)

        # outputs: wheel speeds and the current mode
        # {namespace}: the robot's own ROS namespace, from the environment
        # variable ROBOT_NAMESPACE of its Raspberry Pi (e.g. pi10)
        if '{namespace}' in command_topic:
            namespace = os.environ.get('ROBOT_NAMESPACE', '')
            if not namespace:
                self.get_logger().warn('ROBOT_NAMESPACE is not set: using the robot name for the drive topic')
                namespace = robot
            command_topic = command_topic.replace('{namespace}', namespace)
        command_message = Twist if self.command_type == 'twist' else Float64MultiArray
        self.command_publisher = self.create_publisher(command_message, command_topic.format(robot=robot),
                                                       QUEUE_DEPTH)
        self.get_logger().info(f'commands on {command_topic.format(robot=robot)} ({self.command_type})')
        self.mode_publisher = self.create_publisher(String, f'/{robot}/mode', QUEUE_DEPTH)

        # control loop
        self.period = 1.0 / rate
        self.last_time = None
        # decide right when our own new pose arrives (instead of waiting for
        # the next timer step): the newest data, a few ms less delay
        self.control_on_pose = self.declare_parameter('control_on_pose', False).value
        self.last_log_time = 0.0
        self.decision_count = 0
        self.tick_count = 0
        self.create_timer(self.period, self.on_timer)
        self.get_logger().info(f'{robot} plays role {role} for the {team} team')

    def now(self):
        """
        Summary: Current (simulation) time.
        Input: -
        Output: time in s
        Additional info: with use_sim_time the clock stops while the
                         simulation is paused.
        """
        return self.get_clock().now().nanoseconds / NANOSECONDS_PER_SECOND

    def on_pose(self, name, message):
        """
        Summary: Callback of a pose topic.
        Input: robot name (or 'ball'), geometry_msgs/Pose or PoseStamped
        Output: -
        Additional info: the camera pose is turned into the field frame first
                         (to_field_frame).
        """
        pose = message.pose if isinstance(message, PoseStamped) else message
        self.use_pose(name, pose.position.x, pose.position.y, yaw_of(pose.orientation))

    def use_pose(self, name, camera_x, camera_y, camera_heading):
        """
        Summary: Hands one measured pose to the player.
        Input: robot name (or 'ball'), x, y, heading in the camera frame
        Output: -
        Additional info: the camera pose is turned into the field frame first
                         (to_field_frame).
        """
        x, y, heading = self.to_field_frame(camera_x, camera_y, camera_heading)
        if name == 'ball':
            self.last_ball = (x, y)
        else:
            self.robot_positions[name] = (x, y)
        self.player.on_pose(name, x, y, heading, self.now())

    def subscribe_mocap(self):
        """
        Summary: Subscribes to the motion capture topic once it is seen (timer callback).
        Input: -
        Output: -
        Additional info: the message type is the ROS parameter
                         mocap_message_type, or (if empty) the type the running
                         system reports for the topic.
        """
        type_name = self.mocap_message_type or topic_type(self, self.mocap_topic)
        markers_type = topic_type(self, self.markers_topic)
        bodies_ready = bool(type_name)
        markers_ready = self.ball_source != 'markers' or bool(markers_type)
        if bodies_ready and markers_ready:
            # newest message only (depth 1): an old position is worth nothing
            newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(message_class(type_name), self.mocap_topic, self.on_mocap,
                                     newest, raw=self.fast_mocap)
            self.get_logger().info(f'reading {self.mocap_topic} ({type_name})'
                                   + (', fast byte reader' if self.fast_mocap else ''))
            if self.ball_source == 'markers':
                self.create_subscription(message_class(markers_type), self.markers_topic, self.on_markers,
                                         newest, raw=self.fast_mocap)
                self.get_logger().info(f'ball from the unlabeled markers of {self.markers_topic}')
            self.mocap_timer.cancel()
        else:
            self.get_logger().warn(f'waiting for {self.mocap_topic} / {self.markers_topic} ...')

    def on_mocap(self, message):
        """
        Summary: Callback of the motion capture topic: one message, all bodies.
        Input: the message of /mocap/rigid_bodies
        Output: -
        Additional info: only our six robots and the ball are used (by name);
                         bodies that are not validly tracked are skipped.
        """
        if self.fast_mocap:
            bodies = fast_mocap.rigid_bodies(message, None)
        else:
            bodies = [(name, (pose.position.x, pose.position.y, pose.position.z, pose.orientation.x,
                              pose.orientation.y, pose.orientation.z, pose.orientation.w))
                      for name, pose in tracked_bodies(message)]
        own_pose_arrived = False
        for name, (x, y, z, qx, qy, qz, qw) in bodies:
            heading = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            if name == self.my_name:
                now = self.now()
                if self.last_own_pose_time is not None:
                    self.longest_pose_gap = max(self.longest_pose_gap, now - self.last_own_pose_time)
                self.last_own_pose_time = now
                self.own_pose_count += 1
                own_pose_arrived = True
            if name == self.ball_name and self.ball_source != 'markers':
                self.use_pose('ball', x, y, heading)
            elif name in self.robot_names:
                self.use_pose(name, x, y, heading)
            elif self.ball_source != 'markers' and name.startswith(self.ball_name):
                pass    # a second body on the same ball (ball2): never an obstacle
            elif z < OBSTACLE_MAX_HEIGHT:
                # any other body on the field: an obstacle (never drive into it)
                field_x, field_y, field_heading = self.to_field_frame(x, y, heading)
                self.player.on_obstacle(name, field_x, field_y, field_heading, self.now())
            # every body (also robots of other groups, the probe): no ball there
            field_x, field_y, _ = self.to_field_frame(x, y, 0.0)
            self.body_positions[name] = (field_x, field_y)
        if self.fast_mocap:
            stamp = fast_mocap.stamp(message)
            if stamp > 0.0:
                self.mocap_delay = time.time() - stamp
        # all poses of this camera frame are in: decide now
        if own_pose_arrived and self.control_on_pose and \
                (self.last_time is None or self.now() - self.last_time >= MIN_DECISION_PERIOD):
            self.tick()

    def on_markers(self, message):
        """
        Summary: Finds the ball among the unlabeled markers (callback of /mocap/markers).
        Input: the message of /mocap/markers
        Output: -
        Additional info: a candidate must
                           - lie at ball height (BALL_MARKER_MIN_Z .. MAX_Z),
                           - lie inside the field,
                           - not sit on a robot (a robot can lose one of its
                             own markers, which then shows up unlabeled).
                         Of the candidates, the one closest to the last ball
                         position is taken (stray reflections are ignored).
                         The ball cannot jump: a candidate further than
                         BALL_MAX_JUMP from the last ball is ignored as long
                         as the ball was seen within BALL_LOST_TIME (e.g. the
                         ball is hidden by a robot and only a stray marker is
                         left). After that the closest candidate is taken again.
        """
        candidates = []
        markers = fast_mocap.unlabeled_markers(message) if self.fast_mocap else unlabeled_markers(message)
        for marker_x, marker_y, marker_z in markers:
            x, y, _ = self.to_field_frame(marker_x, marker_y, 0.0)
            at_ball_height = BALL_MARKER_MIN_Z <= marker_z <= BALL_MARKER_MAX_Z
            on_field = self.field.inside(x, y, 0.0)
            on_robot = any(math.hypot(x - robot_x, y - robot_y) < BALL_MARKER_ROBOT_GAP
                           for robot_x, robot_y in self.body_positions.values())
            if at_ball_height and on_field and not on_robot:
                candidates.append((x, y))
        self.ball_candidates = len(candidates)
        if candidates:
            now = self.now()
            ball_x, ball_y = candidates[0]
            if self.last_ball is not None:
                last_x, last_y = self.last_ball
                ball_x, ball_y = min(candidates,
                                     key=lambda point: math.hypot(point[0] - last_x, point[1] - last_y))
                jump = math.hypot(ball_x - last_x, ball_y - last_y)
                if jump > BALL_MAX_JUMP and now - self.last_ball_time < BALL_LOST_TIME:
                    return
            self.last_ball = (ball_x, ball_y)
            self.last_ball_time = now
            self.player.on_pose('ball', ball_x, ball_y, 0.0, now)

    def to_field_frame(self, x, y, heading):
        """
        Summary: Camera coordinates -> field coordinates.
        Input: x, y, heading in the frame of the camera system
        Output: x, y, heading in the field frame (origin at the centre spot,
                x axis towards the blue goal)
        Additional info: shift by the field centre (frame_origin_x/y), then
                         turn by -frame_rotation. With all three parameters 0
                         (simulation) nothing changes.
        """
        shifted_x = x - self.frame_origin_x
        shifted_y = y - self.frame_origin_y
        cosine = math.cos(self.frame_rotation)
        sine = math.sin(self.frame_rotation)
        field_x = cosine * shifted_x + sine * shifted_y
        field_y = -sine * shifted_x + cosine * shifted_y
        return field_x, field_y, heading - self.frame_rotation

    def on_score(self, message):
        """
        Summary: Callback of /referee/score.
        Input: std_msgs/Int32MultiArray [red goals, blue goals]
        Output: -
        Additional info: -
        """
        if len(message.data) >= 2:
            self.player.on_score(message.data[0], message.data[1])

    def on_timer(self):
        """
        Summary: Timer callback: a control step, unless the poses already triggered one.
        Input: -
        Output: -
        Additional info: with control_on_pose the robot decides as soon as
                         its new pose arrives (newest data, ~115 Hz); the timer
                         only keeps the loop (and the watchdog) running when no
                         poses come.
        """
        if self.control_on_pose and self.last_time is not None and self.now() - self.last_time < self.period:
            return
        self.tick()

    def tick(self):
        """
        Summary: One control step.
        Input: -
        Output: -
        Additional info: does nothing while the simulation is paused (the
                         referee is moving the robots).
        """
        now = self.now()
        period = self.period
        if self.last_time is not None:
            period = now - self.last_time
        if period > 0.0:
            self.last_time = now
            self.decision_count += 1
            wheels, status = self.player.tick(now, min(period, MAX_CONTROL_PERIOD))
            pose_age = None if self.last_own_pose_time is None else now - self.last_own_pose_time
            if status is not None and self.pose_timeout > 0.0 and pose_age is not None \
                    and pose_age > self.pose_timeout:
                if pose_age < self.blind_time and self.nobody_near() and self.far_from_areas():
                    # short gap and nobody near: keep driving on the predicted
                    # pose (the player moved our pose forward with our own
                    # commands, see Player.predict_own_pose)
                    status['mode'] = f"{status.get('mode')} (blind)"
                else:
                    # gap too long, or a robot is near: stop
                    wheels = (0.0, 0.0)
                    self.player.driver.reset()
                    status['mode'] = 'no_data'
            self.publish_wheels(wheels[0], wheels[1])
            if status is not None and self.debug_file is not None:
                self.write_debug_line(now, pose_age, status, wheels)
            if status is not None:
                self.mode_publisher.publish(String(data=f"{status.get('mode')} {status.get('safety')}"))
                self.tick_count += 1
                if now - self.last_log_time >= LOG_PERIOD:
                    world = self.player.world
                    me = world.robots[world.my_name]
                    seconds = max(now - self.last_log_time, 1e-3) if self.last_log_time > 0.0 else LOG_PERIOD
                    self.last_log_time = now
                    self.get_logger().info(
                        f"mode {status.get('mode')} safety {status.get('safety')} | "
                        f"me x {me.x:+.2f} y {me.y:+.2f} heading {math.degrees(wrap_angle(me.heading)):+.0f} deg | "
                        f"ball x {world.ball.x:+.2f} y {world.ball.y:+.2f} "
                        f"({self.ball_candidates} ball candidates) | "
                        f"poses {self.own_pose_count / seconds:.0f}/s, longest gap "
                        f"{1000 * self.longest_pose_gap:.0f} ms | decisions {self.decision_count / seconds:.0f}/s"
                        + (f" | camera->Pi {1000 * self.mocap_delay:.0f} ms" if self.mocap_delay is not None else ''))
                    self.decision_count = 0
                    self.own_pose_count = 0
                    self.longest_pose_gap = 0.0

    def nobody_near(self):
        """
        Summary: Is every other robot far enough away to drive on blind?
        Input: -
        Output: True or False
        Additional info: uses the last known positions; robots never seen
                         count as far away.
        """
        world = self.player.world
        me = world.my_track()
        for name, track in world.robots.items():
            if name != world.my_name and track.valid \
                    and math.hypot(track.x - me.x, track.y - me.y) < BLIND_CLEAR_DISTANCE:
                return False
        return True

    def write_debug_line(self, now, pose_age, status, wheels):
        """
        Summary: Writes one line of the debug log.
        Input: time, age of our pose, status, wheel speeds sent
        Output: -
        Additional info: positions in the TEAM frame; the other robots as
                         name:x:y separated by spaces.
        """
        world = self.player.world
        me = world.my_track()
        linear_speed, angular_speed = speeds_from_wheels(wheels[0], wheels[1])
        others = ' '.join(f'{name}:{track.x:.3f}:{track.y:.3f}' for name, track in world.robots.items()
                          if name != world.my_name and track.valid)
        self.debug_file.write(f"{now:.3f},{pose_age if pose_age is not None else -1:.3f},"
                              f"{me.x:.3f},{me.y:.3f},{math.degrees(wrap_angle(me.heading)):.1f},"
                              f"{world.ball.x:.3f},{world.ball.y:.3f},{self.ball_candidates},"
                              f"{status.get('mode')},{status.get('safety')},"
                              f"{linear_speed:.3f},{angular_speed:.3f},{others}\n")
        if self.tick_count % LOG_EVERY_TICKS == 0:
            self.debug_file.flush()

    def far_from_areas(self):
        """
        Summary: Are we far enough from every forbidden penalty area to drive on blind?
        Input: -
        Output: True or False
        Additional info: close to an area we must see where we are: one
                         part of the robot over the line is a foul.
        """
        me = self.player.world.my_track()
        return all(area.signed_distance(me.x, me.y)[0] > BLIND_AREA_DISTANCE
                   for area in self.player.role.forbidden_areas)

    def publish_wheels(self, left_wheel, right_wheel):
        """
        Summary: Sends the command to the robot.
        Input: left and right wheel speed in rad/s
        Output: -
        Additional info: 'wheels': the two wheel speeds as they are.
                         'twist': turned back into v = r (w_l + w_r) / 2 and
                         w = r (w_r - w_l) / L (forward kinematics). If v is
                         above max_command_speed, v and w are scaled down
                         together, so the path keeps its curvature.
        """
        if self.command_type == 'twist':
            linear_speed, angular_speed = speeds_from_wheels(left_wheel, right_wheel)
            if abs(linear_speed) > self.max_command_speed:
                scale = self.max_command_speed / abs(linear_speed)
                linear_speed = linear_speed * scale
                angular_speed = angular_speed * scale
            command = Twist()
            command.linear.x = float(linear_speed)
            command.angular.z = float(angular_speed)
            self.command_publisher.publish(command)
        else:
            self.command_publisher.publish(Float64MultiArray(data=[float(left_wheel), float(right_wheel)]))


def open_debug_log(robot):
    """
    Summary: Opens a new debug log file.
    Input: robot name
    Output: the open file (header line written)
    Additional info: ~/robocup_logs/<robot>_<date>_<time>.csv
    """
    folder = os.path.join(os.path.expanduser('~'), 'robocup_logs')
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, f"{robot}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    debug_file = open(path, 'w')
    debug_file.write('time,pose_age,me_x,me_y,me_heading_deg,ball_x,ball_y,ball_candidates,'
                     'mode,safety,v_cmd,w_cmd,other_robots\n')
    return debug_file


def main(args=None):
    """
    Summary: Entry point: starts the node and stops the robot at the end.
    Input: command line arguments
    Output: -
    Additional info: ROS's own Ctrl+C handler is switched off, so the context
                     is still valid after Ctrl+C and the stop command can be
                     sent before shutting down.
    """
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    node = PlayerNode()
    try:
        # the events executor (newer ROS 2 versions) needs much less CPU per
        # message than the default one; fall back if it does not exist
        try:
            from rclpy.experimental import EventsExecutor
            executor = EventsExecutor()
            node.get_logger().info('events executor')
        except ImportError:
            executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            for _ in range(STOP_REPEAT):
                node.publish_wheels(0.0, 0.0)
        except Exception:     # context already gone: the robot driver's own timeout stops it
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
