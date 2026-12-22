"""
Date: 21.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase two - a three-robot soccer team on the
         real robots (ROS 2 package robocup_team)
Summary: Starts ONE player on a real robot (each student runs his own robot):
             ros2 launch robocup_team real_robot.launch.py robot:=robot5 role:=Z team:=red
                 red:=robot4,robot5,robot6 blue:=robot1,robot2,robot3
                 attacker:=robot5 defender:=robot6
         red / blue are the names of the robots in this game (they change from
         game to game).
         It uses config/real_robot.yaml (topics, camera -> field transform,
         safer margins) and config/real_field.yaml (the measured field, made by
         tools/make_field_yaml.py). Both can be replaced with the arguments
         params_file:=... and field_file:=...
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Summary: Entry point of the launch file.
    Input: -
    Output: LaunchDescription with one player node
    Additional info: arguments robot (default robot5), role (default L),
                     team (default red), red, blue (robot names of this game),
                     attacker, defender (names for the zone teamwork),
                     params_file, field_file.
    """
    config_directory = os.path.join(get_package_share_directory('robocup_team'), 'config')
    robot = LaunchConfiguration('robot')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='robot5',
                              description='name of this robot, as in the motion capture and the field file'),
        DeclareLaunchArgument('team', default_value='red', description='red or blue'),
        DeclareLaunchArgument('red', default_value='', description='red robots of this game, comma separated'),
        DeclareLaunchArgument('blue', default_value='', description='blue robots of this game, comma separated'),
        DeclareLaunchArgument('role', default_value='L',
                              description='real robots: L, S, I, R, Z, Z2 attacker; D defender; K goalkeeper'),
        DeclareLaunchArgument('command_topic', default_value='',
                              description='drive topic of THIS robot if it is not the one of real_robot.yaml '
                                          '(e.g. /commands/velocity for a Kobuki)'),
        DeclareLaunchArgument('attacker', default_value='',
                              description='zone teamwork: motion capture name of our attacker'),
        DeclareLaunchArgument('defender', default_value='',
                              description='our defenders, LEFT one first: robot2,robot3 (or only one name)'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(config_directory, 'real_robot.yaml')),
        DeclareLaunchArgument('field_file', default_value=os.path.join(config_directory, 'real_field.yaml')),
        Node(package='robocup_team', executable='player', name=['player_', robot], output='screen',
             parameters=[LaunchConfiguration('params_file'),
                         {'robot': robot, 'role': LaunchConfiguration('role'), 'team': LaunchConfiguration('team'),
                          'red_robots': LaunchConfiguration('red'), 'blue_robots': LaunchConfiguration('blue'),
                          'command_topic_override': LaunchConfiguration('command_topic'),
                          'attacker_robot': LaunchConfiguration('attacker'),
                          'defender_robot': LaunchConfiguration('defender'),
                          'field_file': LaunchConfiguration('field_file'), 'use_sim_time': False}]),
    ])
