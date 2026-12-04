#!/usr/bin/env python3

"""Start independent offline trajectory pipelines for the three TurtleBots."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('patrol_pkg'), 'config')
    path_speed = LaunchConfiguration('path_speed')
    kx = LaunchConfiguration('kx')
    ky = LaunchConfiguration('ky')
    start_rviz = LaunchConfiguration('start_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    hz = 20.0
    front_point = 0.10
    rviz_config = os.path.join(
        get_package_share_directory('patrol_pkg'),
        'rviz',
        'three_tb3_offline.rviz',
    )

    nodes = []
    for robot in ['tb3_1', 'tb3_2', 'tb3_3']:
        control_file = os.path.join(config_dir, '%s_4m3m_waypoints.yaml' % robot)
        nodes.extend([
            Node(
                package='patrol_pkg',
                executable='offline_waypoint_server',
                namespace=robot,
                name='offline_waypoint_server',
                output='screen',
                parameters=[{
                    'waypoint_file': control_file,
                    'use_sim_time': use_sim_time,
                }],
            ),
            Node(
                package='patrol_pkg',
                executable='offline_trajectory_builder',
                namespace=robot,
                name='offline_trajectory_builder',
                output='screen',
                parameters=[{
                    'path_speed': path_speed,
                    'hz': hz,
                    'front_point': front_point,
                    'use_initial_yaw': False,
                    'use_sim_time': use_sim_time,
                    'odom_relative_to_first_pose': use_sim_time,
                }],
            ),
            Node(
                package='patrol_pkg',
                executable='decoupling_waypoint_follower',
                namespace=robot,
                name='decoupling_waypoint_follower',
                output='screen',
                parameters=[{
                    'control_file': control_file,
                    'kx': kx,
                    'ky': ky,
                    'hz': hz,
                    'front_point': front_point,
                    'use_sim_time': use_sim_time,
                    # Gazebo's stock diff-drive plugin publishes world odom;
                    # use /clock as the opt-in signal to make it relative to spawn.
                    'odom_relative_to_first_pose': use_sim_time,
                }],
            ),
        ])

    return LaunchDescription([
        DeclareLaunchArgument('path_speed', default_value='0.07'),
        DeclareLaunchArgument('kx', default_value='1.0'),
        DeclareLaunchArgument('ky', default_value='1.0'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from Gazebo. Keep false for physical TurtleBots.',
        ),
        *nodes,
        Node(
            package='rviz2',
            executable='rviz2',
            name='offline_waypoint_rviz',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(start_rviz),
            output='screen',
        ),
    ])
