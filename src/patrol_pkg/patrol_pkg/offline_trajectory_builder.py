#!/usr/bin/env python3
"""Build and latch an offline, time-parameterized waypoint trajectory."""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_interfaces.msg import Trajectory
from robot_interfaces.srv import GetWaypoints

from patrol_pkg.trajectories.waypoint_linear import WaypointLinear


def yaw_from_quaternion(quaternion):
    """Return planar yaw from a geometry_msgs quaternion."""
    siny_cosp = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cosy_cosp = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(siny_cosp, cosy_cosp)


class OfflineTrajectoryBuilder(Node):
    """Request YAML waypoints after odom initialization and publish one trajectory."""

    def __init__(self):
        super().__init__('offline_trajectory_builder')
        self.declare_parameter('path_speed', 0.07)
        self.declare_parameter('hz', 20.0)
        self.declare_parameter('front_point', 0.10)
        self.declare_parameter('use_initial_yaw', False)
        self.declare_parameter('odom_relative_to_first_pose', False)

        self.path_speed = float(self.get_parameter('path_speed').value)
        self.hz = float(self.get_parameter('hz').value)
        self.front_point = float(self.get_parameter('front_point').value)
        self.use_initial_yaw = bool(self.get_parameter('use_initial_yaw').value)
        self.odom_relative_to_first_pose = bool(
            self.get_parameter('odom_relative_to_first_pose').value
        )
        if self.path_speed <= 0.0 or self.hz <= 0.0 or self.front_point <= 0.0:
            raise ValueError('path_speed, hz, and front_point must be greater than zero')

        trajectory_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.trajectory_pub = self.create_publisher(
            Trajectory, 'reference_trajectory', trajectory_qos
        )
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.waypoint_client = self.create_client(GetWaypoints, 'get_waypoints')

        self.initial_odom = None
        self.request_future = None
        self.trajectory_published = False
        self.last_odom_warning = 0.0
        self.last_service_warning = 0.0
        self.setup_timer = self.create_timer(0.5, self.setup_loop)
        self.get_logger().info('Waiting for first odom and get_waypoints service...')

    def odom_callback(self, message):
        if self.initial_odom is None:
            self.initial_odom = message
            self.get_logger().info('Received initial odom; trajectory setup can continue.')

    def setup_loop(self):
        if self.trajectory_published:
            return

        now = time.monotonic()
        if self.initial_odom is None:
            if now - self.last_odom_warning >= 10.0:
                self.get_logger().warn('Still waiting for the first odom message.')
                self.last_odom_warning = now
            return

        if self.request_future is not None:
            return

        if not self.waypoint_client.wait_for_service(timeout_sec=0.0):
            if now - self.last_service_warning >= 10.0:
                self.get_logger().warn('Still waiting for get_waypoints service.')
                self.last_service_warning = now
            return

        self.get_logger().info('Requesting offline waypoint sequence.')
        self.request_future = self.waypoint_client.call_async(GetWaypoints.Request())
        self.request_future.add_done_callback(self.waypoint_response_callback)

    def waypoint_response_callback(self, future):
        self.request_future = None
        try:
            response = future.result()
        except Exception as error:  # rclpy futures surface transport failures here.
            self.get_logger().error('get_waypoints request failed: %s' % error)
            return

        if response is None or not response.success or not response.waypoints:
            message = response.message if response is not None else 'empty response'
            self.get_logger().error('get_waypoints returned no usable data: %s' % message)
            return

        if self.initial_odom is None:
            # This is unlikely because requests start only after odom, but remains safe.
            return

        waypoints = [[point.x, point.y] for point in response.waypoints]
        try:
            self.publish_trajectory(waypoints)
        except (TypeError, ValueError) as error:
            self.get_logger().error('Unable to build trajectory: %s' % error)

    def publish_trajectory(self, waypoints):
        pose = self.initial_odom.pose.pose
        initial_yaw = yaw_from_quaternion(pose.orientation)
        if self.odom_relative_to_first_pose:
            # Gazebo's stock plugin reports world odometry.  The follower uses
            # the same first pose as origin, so construct the reference in that
            # relative frame as well.
            init_offset = np.array([
                self.front_point * math.cos(initial_yaw),
                self.front_point * math.sin(initial_yaw),
            ])
        else:
            init_offset = np.array([
                pose.position.x + self.front_point * math.cos(initial_yaw),
                pose.position.y + self.front_point * math.sin(initial_yaw),
            ])
        if self.use_initial_yaw:
            rotation_matrix = np.array([
                [math.cos(initial_yaw), -math.sin(initial_yaw)],
                [math.sin(initial_yaw), math.cos(initial_yaw)],
            ])
        else:
            rotation_matrix = np.identity(2)

        trajectory = WaypointLinear(
            hz=self.hz,
            rotation_matrix=rotation_matrix,
            init_offset=init_offset,
            waypoints=waypoints,
            path_speed=self.path_speed,
        )
        positions, velocities, waypoint_indices = trajectory.to_global_frame()
        if not positions:
            raise ValueError('trajectory contains no sampled positions')

        message = Trajectory()
        for position, velocity in zip(positions, velocities):
            message.positions.append(Point(x=float(position[0]), y=float(position[1]), z=0.0))
            message.velocities.append(
                Vector3(x=float(velocity[0]), y=float(velocity[1]), z=0.0)
            )
        message.waypoint_sample_indices = [int(index) for index in waypoint_indices]
        self.trajectory_pub.publish(message)
        self.trajectory_published = True
        self.get_logger().info(
            'Published %d samples for %d waypoints at %.3f m/s.'
            % (len(message.positions), len(waypoint_indices), self.path_speed)
        )


def main(args=None):
    rclpy.init(args=args)
    node = OfflineTrajectoryBuilder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
