#!/usr/bin/env python3


# cd ~/turtlebot3_ws
# source /opt/ros/humble/setup.bash
# source install/setup.bash
# ros2 run patrol_pkg simple_waypoint_follower

import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value, min_value, max_value):
    return max(min_value, min(value, max_value))


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class SimpleWaypointFollower(Node):

    def __init__(self):
        super().__init__('simple_waypoint_follower')

        default_waypoint_file = os.path.join(
            get_package_share_directory('patrol_pkg'),
            'config',
            'tb3_3_2m_waypoints.yaml',
        )

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('waypoint_file', default_waypoint_file)

        self.odom_topic = (
            self.get_parameter('odom_topic').get_parameter_value().string_value
        )
        self.cmd_vel_topic = (
            self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        )
        waypoint_file = (
            self.get_parameter('waypoint_file').get_parameter_value().string_value
        )

        config = self.load_config(waypoint_file)
        self.waypoints_m = config['waypoints_m']
        control = config['control']

        self.k_linear = float(control['k_linear'])
        self.k_angular = float(control['k_angular'])
        self.max_linear_speed = float(control['max_linear_speed'])
        self.max_angular_speed = float(control['max_angular_speed'])
        self.goal_tolerance = float(control['goal_tolerance'])
        self.yaw_tolerance = float(control['yaw_tolerance'])
        control_frequency = float(control['control_frequency'])
        self.waypoint_pause_sec = float(control.get('waypoint_pause_sec', 0.5))

        self.current_pose = None
        self.start_pose = None
        self.targets = []
        self.current_index = 0
        self.finished = False
        self.pause_until = None

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10,
        )
        self.timer = self.create_timer(1.0 / control_frequency, self.control_loop)

        self.get_logger().info(
            'Loaded %d waypoints from %s' % (len(self.waypoints_m), waypoint_file)
        )
        self.get_logger().info(
            'Subscribing %s, publishing %s' % (self.odom_topic, self.cmd_vel_topic)
        )
        self.get_logger().info('Waiting for first odom message...')

    def load_config(self, waypoint_file):
        with open(waypoint_file, 'r', encoding='utf-8') as file:
            config = yaml.safe_load(file)

        if config.get('frame_mode') != 'relative_start':
            raise ValueError('Only frame_mode=relative_start is supported now')

        waypoints = config.get('waypoints_m')
        if not isinstance(waypoints, list) or len(waypoints) == 0:
            raise ValueError('waypoints_m must be a non-empty list')

        for waypoint in waypoints:
            if not isinstance(waypoint, list) or len(waypoint) != 2:
                raise ValueError('Each waypoint must be [x, y]')

        control = config.get('control', {})
        required_control_keys = [
            'k_linear',
            'k_angular',
            'max_linear_speed',
            'max_angular_speed',
            'goal_tolerance',
            'yaw_tolerance',
            'control_frequency',
        ]
        missing = [key for key in required_control_keys if key not in control]
        if missing:
            raise ValueError('Missing control keys: %s' % ', '.join(missing))

        return config

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.current_pose = (position.x, position.y, yaw)

        if self.start_pose is None:
            self.start_pose = self.current_pose
            start_x, start_y, _ = self.start_pose
            self.targets = [
                (start_x + float(waypoint[0]), start_y + float(waypoint[1]))
                for waypoint in self.waypoints_m
            ]
            self.get_logger().info(
                'Set odom start at x=%.3f, y=%.3f, yaw=%.3f'
                % self.start_pose
            )

    def control_loop(self):
        if self.current_pose is None or self.start_pose is None:
            return

        if self.finished:
            self.publish_stop()
            return

        if self.pause_until is not None:
            if time.monotonic() < self.pause_until:
                self.publish_stop()
                return
            self.pause_until = None

        if self.current_index >= len(self.targets):
            self.finished = True
            self.publish_stop()
            self.get_logger().info('All waypoints reached. Robot stopped.')
            return

        x, y, yaw = self.current_pose
        goal_x, goal_y = self.targets[self.current_index]
        dx = goal_x - x
        dy = goal_y - y
        distance = math.hypot(dx, dy)

        if distance <= self.goal_tolerance:
            self.get_logger().info(
                'Reached waypoint %d/%d, error=%.3f m'
                % (self.current_index + 1, len(self.targets), distance)
            )
            self.current_index += 1
            self.publish_stop()
            self.pause_until = time.monotonic() + self.waypoint_pause_sec
            return

        target_yaw = math.atan2(dy, dx)
        yaw_error = normalize_angle(target_yaw - yaw)

        # 耦合控制：边转边走。用航向误差的余弦衰减线速度，
        # 误差小时几乎全速，误差接近 90 度时趋于 0，超过 90 度才原地掉头。
        heading_factor = max(0.0, math.cos(yaw_error))

        cmd = Twist()
        cmd.linear.x = clamp(
            self.k_linear * distance * heading_factor,
            0.0,
            self.max_linear_speed,
        )
        cmd.angular.z = clamp(
            self.k_angular * yaw_error,
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        self.cmd_pub.publish(cmd)

    def publish_stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = SimpleWaypointFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt. Stopping robot.')
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
