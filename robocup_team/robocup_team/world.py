"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: The world model of one player: the poses of the six robots and of the
         ball in the team frame, their velocities (estimated from the poses),
         the score and the match time.
"""
import math
from collections import deque

from .geom import wrap_angle
from .parameters import (OBSTACLE_TIMEOUT, BALL_VELOCITY_FILTER_GAIN, BALL_VELOCITY_WINDOW, MIN_VELOCITY_TIME,
                         POSE_HISTORY_LENGTH, ROBOT_VELOCITY_FILTER_GAIN, ROBOT_VELOCITY_WINDOW,
                         SAME_STEP_TIME, TELEPORT_DISTANCE)


class Track:
    """
    Summary: Pose and velocity of one object (a robot or the ball).
    Additional info: members valid, x, y, heading, velocity_x, velocity_y,
                     angular_velocity, last_time, history (recent poses).
    """

    def __init__(self, filter_gain=ROBOT_VELOCITY_FILTER_GAIN, window=ROBOT_VELOCITY_WINDOW):
        """
        Summary: An empty track (no pose received yet).
        Input: filter_gain (0..1) and window (s) of the velocity estimate
        Output: -
        Additional info: -
        """
        self.filter_gain = filter_gain
        self.window = window
        self.valid = False
        self.x = 0.0
        self.y = 0.0
        self.heading = 0.0
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.angular_velocity = 0.0
        self.last_time = None
        self.history = deque(maxlen=POSE_HISTORY_LENGTH)

    def update(self, x, y, heading, time):
        """
        Summary: Stores a new pose and updates the velocity estimate.
        Input: x, y, heading (team frame) and the time of the pose
        Output: -
        Additional info: the velocity is the change of the pose over a short
                         time window (less sensitive to pose noise than one
                         step), smoothed by a first-order filter:
                         v += gain * (v_measured - v).
                         A jump bigger than TELEPORT_DISTANCE is a reset by the
                         referee: the history is cleared.
        """
        same_step = self.valid and time - self.last_time <= SAME_STEP_TIME
        if same_step:
            # same simulation step: only keep the newest pose
            self.x = x
            self.y = y
            self.heading = heading
        else:
            # the referee moved the object: start again
            if self.valid and math.hypot(x - self.x, y - self.y) > TELEPORT_DISTANCE:
                self.valid = False
            if not self.valid:
                self.history.clear()
                self.velocity_x = 0.0
                self.velocity_y = 0.0
                self.angular_velocity = 0.0
                self.valid = True
            self.x = x
            self.y = y
            self.heading = heading
            self.last_time = time
            self.history.append((time, x, y, heading))
            self.update_velocity(x, y, heading, time)

    def update_velocity(self, x, y, heading, time):
        """
        Summary: Finite difference between the newest pose and the oldest pose
                 inside the time window, then first-order filtering.
        Input: the newest pose and its time
        Output: -
        Additional info: -
        """
        # oldest sample that is still inside the window
        old_samples = [sample for sample in self.history if time - sample[0] <= self.window]
        old_time, old_x, old_y, old_heading = old_samples[0]
        time_difference = time - old_time
        if time_difference > MIN_VELOCITY_TIME:
            gain = self.filter_gain
            measured_x = (x - old_x) / time_difference
            measured_y = (y - old_y) / time_difference
            measured_angular = wrap_angle(heading - old_heading) / time_difference
            self.velocity_x += gain * (measured_x - self.velocity_x)
            self.velocity_y += gain * (measured_y - self.velocity_y)
            self.angular_velocity += gain * (measured_angular - self.angular_velocity)

    @property
    def speed(self):
        """
        Summary: Speed (length of the velocity).
        Input: -
        Output: speed in m/s
        Additional info: -
        """
        return math.hypot(self.velocity_x, self.velocity_y)


class World:
    """
    Summary: Everything one player knows, in the team frame.
    Additional info: members field, my_name, teammate_names, enemy_names,
                     robots (name -> Track), ball (Track), time, start_time,
                     our_score, enemy_score, last_safety_reason.
    """

    def __init__(self, field, my_name, teammate_names, enemy_names):
        """
        Summary: An empty world model.
        Input: the field, the name of this robot, the names of the two
               teammates and of the three enemy robots
        Output: -
        Additional info: -
        """
        self.field = field
        self.my_name = my_name
        self.teammate_names = list(teammate_names)
        self.enemy_names = list(enemy_names)
        all_names = [my_name] + self.teammate_names + self.enemy_names
        self.robots = {name: Track() for name in all_names}
        # every other tracked body on the field (robots not in this game,
        # parked robots, ...): only obstacles for the safety filter
        self.obstacles = {}
        self.ball = Track(BALL_VELOCITY_FILTER_GAIN, BALL_VELOCITY_WINDOW)
        self.time = 0.0
        self.start_time = None
        self.our_score = 0
        self.enemy_score = 0
        self.last_safety_reason = ''      # why the safety filter changed our last command

    def ready(self):
        """
        Summary: Do we know our own pose and the ball?
        Input: -
        Output: True or False
        Additional info: the player does nothing before.
        """
        return self.ball.valid and self.robots[self.my_name].valid

    def my_track(self):
        """
        Summary: Our own track.
        Input: -
        Output: Track of this robot
        Additional info: -
        """
        return self.robots[self.my_name]

    def other_robots(self):
        """
        Summary: All robots except this one that have a pose, and the obstacles.
        Input: -
        Output: list of (name, Track)
        Additional info: obstacles = other tracked bodies on the field, seen
                         within the last OBSTACLE_TIMEOUT. Used by the safety
                         filter (never drive into anything).
        """
        robots = [(name, track) for name, track in self.robots.items()
                  if name != self.my_name and track.valid]
        obstacles = [(name, track) for name, track in self.obstacles.items()
                     if track.valid and track.last_time is not None
                     and self.time - track.last_time < OBSTACLE_TIMEOUT]
        return robots + obstacles

    def teammate_tracks(self):
        """
        Summary: Tracks of the two teammates that have a pose.
        Input: -
        Output: list of Track
        Additional info: -
        """
        return [self.robots[name] for name in self.teammate_names if self.robots[name].valid]

    def enemy_tracks(self):
        """
        Summary: Tracks of the enemy robots that have a pose.
        Input: -
        Output: list of Track
        Additional info: -
        """
        return [self.robots[name] for name in self.enemy_names if self.robots[name].valid]

    def match_time(self):
        """
        Summary: Time since this player started playing.
        Input: -
        Output: time in s
        Additional info: used to know when the last minute starts.
        """
        elapsed = 0.0
        if self.start_time is not None:
            elapsed = self.time - self.start_time
        return elapsed
