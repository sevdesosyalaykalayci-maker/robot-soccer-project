"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: One player = world model + role + safety filter + driver. It contains
         no ROS code, so the same player runs in the ROS 2 node
         (player_node.py) and in the offline test simulator (testing/).
"""
from .field import TeamFrame
from .motion import Driver, SafetyFilter, StuckDetector
from .parameters import MAX_ACCELERATION, MAX_ANGULAR_ACCELERATION, MAX_ANGULAR_SPEED, MAX_DECELERATION
from . import base_roles, defender, keeper, lean_attacker, team_zones  # noqa: F401  (register all roles)
from .roles import ROLES
from .world import Track, World


class Player:
    """
    Summary: The decision making of one robot.
    Additional info: members frame (world <-> team frame), world, role,
                     safety, driver, stuck_detector, last_status.
    """

    def __init__(self, field, team, my_name, teammate_names, enemy_names, role_name, parameters=None):
        """
        Summary: Builds the parts of the player.
        Input: field, team ('red'/'blue'), robot names, role name
               ('A', 'B', 'C', or a test role), parameters (dict from the ROS
               parameters; may contain 'a_max', 'a_brake', 'turn_acceleration',
               'max_turn', 'turn_scale', 'predict_time' and 'safety')
        Output: -
        Additional info: the careless test role 'chaser' gets no robot safety.
        """
        parameters = parameters or {}
        self.frame = TeamFrame(team)
        self.world = World(field, my_name, teammate_names, enemy_names)
        self.role = ROLES[role_name](field, parameters)
        safety_parameters = dict(parameters.get('safety', {}))
        if role_name == 'chaser':
            safety_parameters['ignore_robots'] = True
        # rule change of 22.12.2026: no robot may be in a penalty area
        # (keeper_in_area: the goalkeeper is the exception and may be in OUR area)
        self.empty_areas = parameters.get('empty_areas', False)
        self.keeper_in_area = parameters.get('keeper_in_area', False)
        self.safety = SafetyFilter(field, **safety_parameters)
        self.driver = Driver(parameters.get('a_max', MAX_ACCELERATION),
                             parameters.get('a_brake', MAX_DECELERATION),
                             parameters.get('turn_acceleration', MAX_ANGULAR_ACCELERATION),
                             parameters.get('max_turn', MAX_ANGULAR_SPEED),
                             parameters.get('turn_scale', 1.0))
        self.stuck_detector = StuckDetector()
        self.last_status = {}
        # delay compensation: the camera pose is this old when it is used
        self.predict_time = parameters.get('predict_time', 0.0)
        self.turned_since_pose = 0.0       # rad turned (commanded) since the last camera pose
        self.pose_time_seen = None

    def on_pose(self, name, x, y, heading, time):
        """
        Summary: A new pose of a robot or of the ball arrived.
        Input: name ('ball' or a robot name), pose in the WORLD frame, time
        Output: -
        Additional info: the pose is turned into the team frame first.
        """
        team_x, team_y, team_heading = self.frame.pose_to_team(x, y, heading)
        if name == 'ball':
            track = self.world.ball
        else:
            track = self.world.robots.get(name)
        if track is not None:
            track.update(team_x, team_y, team_heading, time)

    def on_obstacle(self, name, x, y, heading, time):
        """
        Summary: A pose of another tracked body (not a robot of this game).
        Input: name, pose in the WORLD frame, time
        Output: -
        Additional info: kept as an obstacle for the safety filter only.
        """
        team_x, team_y, team_heading = self.frame.pose_to_team(x, y, heading)
        track = self.world.obstacles.get(name)
        if track is None:
            track = Track()
            self.world.obstacles[name] = track
        track.update(team_x, team_y, team_heading, time)

    def on_score(self, red_score, blue_score):
        """
        Summary: The referee published the score.
        Input: goals of red and of blue
        Output: -
        Additional info: stored as our score / enemy score.
        """
        if self.frame.team == 'red':
            self.world.our_score = red_score
            self.world.enemy_score = blue_score
        else:
            self.world.our_score = blue_score
            self.world.enemy_score = red_score

    def tick(self, time, period):
        """
        Summary: One control step.
        Input: current time, control period (s)
        Output: ((left wheel, right wheel) in rad/s, status dict); the status
                is None until the player knows its own pose and the ball
        Additional info: role -> stuck detection -> safety filter -> driver.
        """
        world = self.world
        world.time = time
        wheels = (0.0, 0.0)
        status = None
        if world.ready():
            if world.start_time is None:
                world.start_time = time
            # 0. delay compensation: decide with the pose we will have when
            #    the command takes effect, not with the old camera pose
            measured_pose = self.predict_own_pose(time)
            if self.empty_areas:
                field = world.field
                self.role.forbidden_areas = [field.own_penalty_area, field.enemy_penalty_area]
                if self.role.name == 'K' and self.keeper_in_area:
                    self.role.forbidden_areas = [field.enemy_penalty_area]
            # 1. the role decides
            linear, angular, status = self.role.step(world)
            # 2. back off if we are stuck
            back_off = self.stuck_detector.check(world, linear)
            if back_off is not None:
                linear, angular = back_off
                status['mode'] = 'unstuck'
            # 3. the safety filter checks the command (rules 2-5); the small area
            #    margin is only used while the attacker shoots
            linear, angular = self.safety.apply(world, linear, angular, self.role.forbidden_areas,
                                                shooting=status.get('mode') == 'shoot')
            world.last_safety_reason = self.safety.last_reason
            if measured_pose is not None:
                me = world.my_track()
                me.x, me.y, me.heading = measured_pose
            status.update(robot=world.my_name, role=self.role.name, stamp=time,
                          safety=self.safety.last_reason)
            self.last_status = status
            # 4. acceleration limits and wheel speeds
            wheels = self.driver.wheel_command(linear, angular, period)
            # dead reckoning until the next camera pose (predict_own_pose)
            self.turned_since_pose += self.driver.angular_speed * period
        return wheels, status

    def predict_own_pose(self, time):
        """
        Summary: Turns our own heading forward: through data pauses and by the delay.
        Input: current time
        Output: the measured pose (x, y, heading) to put back afterwards, or
                None if nothing is predicted
        Additional info: 1. DATA PAUSE: while no new camera pose arrives, the
                         robot keeps turning with the turn speeds we commanded
                         since the last pose (summed up step by step in
                         turned_since_pose). Without this the robot saw a
                         frozen heading during Wi-Fi pauses, kept commanding a
                         full turn and spun round (real logs: up to 42 pauses
                         per minute, hundreds of "blind" decisions with hard
                         turning).
                         2. DELAY (predict_time, 0 = off): additionally
                         heading += w * predict_time.
                         Only the HEADING is predicted: the ball arrives with
                         the same delay, so the old positions of robot and ball
                         still fit together (predicting only our position puts
                         the robot "into" the ball while pushing).
        """
        me = self.world.my_track()
        if me.last_time != self.pose_time_seen:
            self.pose_time_seen = me.last_time      # a new camera pose: start again
            self.turned_since_pose = 0.0
        if self.turned_since_pose == 0.0 and self.predict_time <= 0.0:
            return None
        measured_pose = (me.x, me.y, me.heading)
        me.heading += self.turned_since_pose + self.driver.angular_speed * self.predict_time
        return measured_pose
