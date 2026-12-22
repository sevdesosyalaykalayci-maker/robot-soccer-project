"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: Starts the three player nodes of one team (the simulation must already
         run):
             ros2 launch robocup_team team.launch.py                  # red: B, A, C
             ros2 launch robocup_team team.launch.py team:=blue roles:=B,A,C
         `roles` lists the roles of robot 1, 2 and 3 in the order of field.yaml.
         Robot 2 starts in the middle, right behind the ball, so it is the
         attacker (A).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_players(context):
    """
    Summary: Creates one player node per robot of the team.
    Input: launch context (arguments team, roles, use_sim_time)
    Output: list of Node actions
    Additional info: every node gets config/team.yaml plus its robot, role and team.
    """
    team = LaunchConfiguration('team').perform(context)
    roles = LaunchConfiguration('roles').perform(context).split(',')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    params_file = os.path.join(get_package_share_directory('robocup_team'), 'config', 'team.yaml')
    nodes = []
    for i, role in enumerate(roles):
        robot = f'{team}_{i + 1}'
        nodes.append(Node(
            package='robocup_team', executable='player', name=f'player_{robot}',
            output='screen',
            parameters=[params_file, {'robot': robot, 'role': role, 'team': team,
                                      'use_sim_time': use_sim_time}]))
    return nodes


def generate_launch_description():
    """
    Summary: Entry point of the launch file.
    Input: -
    Output: LaunchDescription
    Additional info: arguments team (default red), roles (default B,A,C), use_sim_time.
    """
    return LaunchDescription([
        DeclareLaunchArgument('team', default_value='red'),
        DeclareLaunchArgument('roles', default_value='B,A,C',
                              description='roles of robot 1,2,3: A attacker, B goalkeeper, '
                                          'C defender (chaser, idle for tests)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=make_players),
    ])
