"""
Date: 16.12.2026
Developed by: Tim Bendele
Project: EE 451 Term Project 2026, phase one - a three-robot soccer team for the
         robocup_sim simulation (ROS 2 package robocup_team)
Summary: A full test match in Gazebo: the field of robocup_sim, the six robots,
         the referee, our red team and an opponent of your choice:
             ros2 launch robocup_team match.launch.py                  # vs random walk
             ros2 launch robocup_team match.launch.py opponent:=team   # vs our own team
             ros2 launch robocup_team match.launch.py opponent:=pro    # vs the test opponent
             ros2 launch robocup_team match.launch.py opponent:=chaser # vs three ball chasers
             ros2 launch robocup_team match.launch.py opponent:=none gui:=false
         It is robocup_sim/launch/robocup.launch.py with one change: the random
         walk drives only the blue robots (or nothing), so it does not fight our
         nodes for the red wheels. robocup_sim itself is not modified.
"""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

RED = '0.85 0.12 0.12 1'
BLUE = '0.12 0.25 0.85 1'
WORLD = 'soccer_field'
START_DELAY = 21.0      # s, the controllers of the six robots are up by then


def read_field(field_path):
    """
    Summary: Reads field.yaml.
    Input: path of field.yaml
    Output: the ros__parameters dict
    Additional info: -
    """
    with open(field_path) as file:
        return yaml.safe_load(file)['/**']['ros__parameters']


def team_nodes(team, roles, params_file):
    """
    Summary: Creates the three player nodes of a team.
    Input: team name, list of three roles, path of config/team.yaml
    Output: list of Node actions
    Additional info: -
    """
    return [Node(package='robocup_team', executable='player', name=f'player_{team}_{i + 1}',
                 output='screen',
                 parameters=[params_file, {'robot': f'{team}_{i + 1}', 'role': r, 'team': team,
                                           'use_sim_time': True}])
            for i, r in enumerate(roles)]


def opponents(context, field, params_file):
    """
    Summary: Creates the red team and the chosen blue opponent, started after the robot controllers are up.
    Input: launch context (argument opponent: random, team, chaser, pro or none), field parameters, path of config/team.yaml
    Output: list with one TimerAction
    Additional info: -
    """
    opp = LaunchConfiguration('opponent').perform(context)
    blue = field['blue']['robots']
    if opp == 'random':
        nodes = [Node(package='robocup_sim', executable='random_walk', name='random_walk',
                      output='screen', parameters=[{'robots': blue, 'use_sim_time': True}])]
    elif opp == 'team':
        nodes = team_nodes('blue', LaunchConfiguration('blue_roles').perform(context).split(','),
                           params_file)
    elif opp == 'chaser':
        nodes = team_nodes('blue', ['chaser', 'chaser', 'chaser'], params_file)
    elif opp == 'pro':
        nodes = team_nodes('blue', ['pro_B', 'pro_A', 'pro_C'], params_file)
    else:
        nodes = []
    red = team_nodes('red', LaunchConfiguration('red_roles').perform(context).split(','), params_file)
    return [TimerAction(period=START_DELAY, actions=red + nodes)]


def generate_launch_description():
    """
    Summary: Entry point of the launch file: Gazebo, bridge, robots, controllers, referee and the teams.
    Input: -
    Output: LaunchDescription
    Additional info: -
    """
    sim_share = get_package_share_directory('robocup_sim')
    urdf_path = os.path.join(sim_share, 'urdf', 'robocup_robot.urdf.xacro')
    world_path = os.path.join(sim_share, 'worlds', 'soccer_field.sdf')
    field_path = os.path.join(sim_share, 'config', 'field.yaml')
    params_file = os.path.join(get_package_share_directory('robocup_team'), 'config', 'team.yaml')
    field = read_field(field_path)

    robots = []
    for team, color in (('red', RED), ('blue', BLUE)):
        poses = field[team]['start_poses']
        for i, name in enumerate(field[team]['robots']):
            robots.append((name, *poses[3 * i: 3 * i + 3], color))

    gui = LaunchConfiguration('gui')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PythonExpression([
            "'-r -v 1 ", world_path, "' + ('' if '", gui, "' == 'true' else ' -s')"])}.items())

    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/model/ball/pose@geometry_msgs/msg/Pose[gz.msgs.Pose']
    for name, *_ in robots:
        bridge_args.append(f'/model/{name}/pose@geometry_msgs/msg/Pose[gz.msgs.Pose')
    bridge_args.append(f'/world/{WORLD}/control@ros_gz_interfaces/srv/ControlWorld')
    bridge_args.append(f'/world/{WORLD}/set_pose@ros_gz_interfaces/srv/SetEntityPose')

    actions = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('opponent', default_value='random',
                              description='random | team | chaser | pro | none'),
        DeclareLaunchArgument('red_roles', default_value='B,A,C'),
        DeclareLaunchArgument('blue_roles', default_value='B,A,C'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(Path(sim_share).parent)),
        gazebo,
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='bridge',
             arguments=bridge_args, output='screen'),
    ]

    for i, (name, x, y, yaw, color) in enumerate(robots):
        description = ParameterValue(
            Command(['xacro ', urdf_path, ' name:=', name, ' color:="', color, '"']), value_type=str)
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', namespace=name, output='log',
            parameters=[{'robot_description': description, 'use_sim_time': True}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
        actions.append(TimerAction(period=3.0, actions=[Node(
            package='ros_gz_sim', executable='create', name=f'spawn_{name}', output='log',
            arguments=['-topic', f'/{name}/robot_description', '-name', name,
                       '-x', str(x), '-y', str(y), '-z', '0.0', '-Y', str(yaw)])]))
        actions.append(TimerAction(period=14.0 + 0.8 * i, actions=[Node(
            package='controller_manager', executable='spawner', name=f'spawner_{name}',
            output='log',
            arguments=['joint_state_broadcaster', 'wheel_velocity_controller',
                       '--controller-manager', f'/{name}/controller_manager',
                       '--controller-manager-timeout', '60'])]))

    actions.append(TimerAction(period=START_DELAY, actions=[Node(
        package='robocup_sim', executable='referee', name='referee', output='screen',
        parameters=[field_path, {'use_sim_time': True, 'world': WORLD}])]))
    actions.append(OpaqueFunction(function=lambda ctx: opponents(ctx, field, params_file)))
    return LaunchDescription(actions)
