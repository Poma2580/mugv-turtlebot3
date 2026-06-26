#!/usr/bin/env python3

# PC 端一键启动：同时跟踪 tb3_1 / tb3_2 / tb3_3 三车航点。
#
# 前提：
#   1. 三台车 + 本机 ROS_DOMAIN_ID 一致。
#   2. 每台车已用对应命名空间启动 bringup：
#        ros2 launch turtlebot3_bringup robot.launch.py namespace:=tb3_1
#      使话题变为 /tb3_1/odom、/tb3_1/cmd_vel ……
#   3. 用法：
#        ros2 launch patrol_pkg three_tb3_follow.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('patrol_pkg'),
        'config',
    )

    robots = ['tb3_1', 'tb3_2', 'tb3_3']

    nodes = []
    for robot in robots:
        nodes.append(
            Node(
                package='patrol_pkg',
                executable='simple_waypoint_follower',
                namespace=robot,
                name='waypoint_follower',
                output='screen',
                parameters=[{
                    'odom_topic': '/%s/odom' % robot,
                    'cmd_vel_topic': '/%s/cmd_vel' % robot,
                    'waypoint_file': os.path.join(
                        config_dir, '%s_2m_waypoints.yaml' % robot
                    ),
                }],
            )
        )

    return LaunchDescription(nodes)
