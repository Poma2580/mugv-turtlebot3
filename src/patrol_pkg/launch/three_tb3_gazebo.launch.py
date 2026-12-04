#!/usr/bin/env python3
"""Launch an empty Gazebo world and three namespaced TurtleBot3 Burgers."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROBOTS = (
    ('tb3_1', 2.0, 2.8),
    ('tb3_2', 1.2, 0.0),
    ('tb3_3', 3.0, 0.1),
)


def generate_launch_description():
    gazebo_share = get_package_share_directory('gazebo_ros')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    world = os.path.join(tb3_gazebo_share, 'worlds', 'empty_world.world')
    model_path = os.path.join(
        tb3_gazebo_share, 'models', 'turtlebot3_burger', 'model.sdf'
    )
    urdf_path = os.path.join(tb3_gazebo_share, 'urdf', 'turtlebot3_burger.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    actions = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use Gazebo simulation clock.',
        ),
        DeclareLaunchArgument(
            'gui', default_value='true', description='Start the Gazebo client.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gzserver.launch.py')
            ),
            launch_arguments={'world': world}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gzclient.launch.py')
            ),
            condition=IfCondition(gui),
        ),
    ]

    for name, x_pose, y_pose in ROBOTS:
        actions.extend([
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace=name,
                name='robot_state_publisher',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'robot_description': robot_description,
                    'frame_prefix': '%s/' % name,
                }],
            ),
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_%s' % name,
                arguments=[
                    '-entity', name,
                    '-file', model_path,
                    '-x', str(x_pose),
                    '-y', str(y_pose),
                    '-z', '0.01',
                    '-Y', '0.0',
                    '-robot_namespace', name,
                ],
                output='screen',
            ),
        ])

    return LaunchDescription(actions)
