#!/usr/bin/env python3
"""Time-open-loop waypoint tracking with the TurtleBot front-point decoupling law."""

import math
import os

import rclpy
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from robot_interfaces.msg import Trajectory
from std_msgs.msg import Bool


def clamp(value, lower, upper):
    return max(lower, min(value, upper))


def yaw_from_quaternion(quaternion):
    siny_cosp = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cosy_cosp = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(siny_cosp, cosy_cosp)


class DecouplingWaypointFollower(Node):
    """Follow a latched trajectory without stopping at intermediate waypoints."""

    def __init__(self):
        super().__init__('decoupling_waypoint_follower')
        self.declare_parameter('control_file', '')
        self.declare_parameter('kx', 1.0)
        self.declare_parameter('ky', 1.0)
        self.declare_parameter('front_point', 0.10)
        self.declare_parameter('hz', 20.0)
        self.declare_parameter('odom_relative_to_first_pose', False)

        self.kx = float(self.get_parameter('kx').value)
        self.ky = float(self.get_parameter('ky').value)
        self.front_point = float(self.get_parameter('front_point').value)
        self.hz = float(self.get_parameter('hz').value)
        self.odom_relative_to_first_pose = bool(
            self.get_parameter('odom_relative_to_first_pose').value
        )
        if self.front_point <= 0.0 or self.hz <= 0.0:
            raise ValueError('front_point and hz must be greater than zero')

        control = self.load_control(self.get_parameter('control_file').value)
        self.max_linear_speed = float(control.get('max_linear_speed', 0.20))
        self.max_angular_speed = float(control.get('max_angular_speed', 1.20))
        if self.max_linear_speed <= 0.0 or self.max_angular_speed <= 0.0:
            raise ValueError('configured speed limits must be greater than zero')

        trajectory_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.goal_reached_pub = self.create_publisher(Bool, 'goal_reached', 10)
        self.ref_signal_pub = self.create_publisher(PointStamped, 'ref_signal', 10)
        self.xb_signal_pub = self.create_publisher(PointStamped, 'xb_signal', 10)
        self.ref_path_pub = self.create_publisher(Path, 'ref_path', 10)
        self.real_path_pub = self.create_publisher(Path, 'real_path', 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.trajectory_sub = self.create_subscription(
            Trajectory, 'reference_trajectory', self.trajectory_callback, trajectory_qos
        )

        self.current_pose = None
        self.odom_origin_xy = None
        self.reset_tracking_state(clear_trajectory=True)
        self.timer = self.create_timer(1.0 / self.hz, self.control_loop)
        self.get_logger().info('Waiting for odom and a latched reference_trajectory.')

    def load_control(self, path):
        if not path or not os.path.isfile(path):
            self.get_logger().error('Control file does not exist: %s' % path)
            return {}
        try:
            with open(path, 'r', encoding='utf-8') as yaml_file:
                data = yaml.safe_load(yaml_file) or {}
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error('Unable to read control file %s: %s' % (path, error))
            return {}
        control = data.get('control', {})
        if not isinstance(control, dict):
            self.get_logger().error('control section in %s is invalid' % path)
            return {}
        return control

    def odom_callback(self, message):
        position = message.pose.pose.position
        x = float(position.x)
        y = float(position.y)
        if self.odom_relative_to_first_pose:
            if self.odom_origin_xy is None:
                self.odom_origin_xy = (x, y)
                self.get_logger().info(
                    'Using first odom as relative origin: x=%.4f y=%.4f' % (x, y)
                )
            x -= self.odom_origin_xy[0]
            y -= self.odom_origin_xy[1]
        self.current_pose = (
            x,
            y,
            yaw_from_quaternion(message.pose.pose.orientation),
        )

    def trajectory_callback(self, message):
        if len(message.positions) != len(message.velocities):
            self.get_logger().error(
                'Rejected trajectory: positions and velocities have different lengths.'
            )
            return
        if not message.positions:
            self.get_logger().error('Rejected empty trajectory.')
            return

        self.publish_stop()
        self.reset_tracking_state(clear_trajectory=True)
        self.ref_positions = [[point.x, point.y] for point in message.positions]
        self.ref_velocities = [[velocity.x, velocity.y] for velocity in message.velocities]
        self.waypoint_sample_indices = [int(index) for index in message.waypoint_sample_indices]
        if not self.waypoint_sample_indices:
            self.get_logger().error(
                'Trajectory has no waypoint_sample_indices; goal events are disabled.'
            )
        self.get_logger().info(
            'Received trajectory with %d samples and %d waypoint indices.'
            % (len(self.ref_positions), len(self.waypoint_sample_indices))
        )

    def reset_tracking_state(self, clear_trajectory):
        self.traj_index = 0
        self.next_wp_idx = 1
        self.real_x = []
        self.real_y = []
        self.ref_path = Path()
        self.real_path = Path()
        self.control_cycles = 0
        if clear_trajectory:
            self.ref_positions = []
            self.ref_velocities = []
            self.waypoint_sample_indices = []

    def front_point_position(self):
        x, y, theta = self.current_pose
        return (
            x + self.front_point * math.cos(theta),
            y + self.front_point * math.sin(theta),
        )

    def control(self, ref_position, ref_velocity):
        """Apply the required analytical inverse of the front-point kinematics."""
        xb, yb = self.front_point_position()
        _, _, theta = self.current_pose
        u1 = ref_velocity[0] - self.kx * (xb - ref_position[0])
        u2 = ref_velocity[1] - self.ky * (yb - ref_position[1])
        linear = math.cos(theta) * u1 + math.sin(theta) * u2
        angular = (
            -math.sin(theta) * u1 + math.cos(theta) * u2
        ) / self.front_point
        return (
            clamp(linear, -self.max_linear_speed, self.max_linear_speed),
            clamp(angular, -self.max_angular_speed, self.max_angular_speed),
        )

    def control_loop(self):
        if not self.ref_positions:
            return
        if self.current_pose is None:
            return

        if self.traj_index >= len(self.ref_positions):
            self.finish_trajectory()
            return

        reference = self.ref_positions[self.traj_index]
        velocity = self.ref_velocities[self.traj_index]
        xb, yb = self.front_point_position()
        self.real_x.append(xb)
        self.real_y.append(yb)

        linear, angular = self.control(reference, velocity)
        command = Twist()
        command.linear.x = float(linear)
        command.angular.z = float(angular)
        self.cmd_vel_pub.publish(command)

        current_time = self.get_clock().now().to_msg()
        self.publish_reference_signal(current_time, reference)
        self.publish_front_point_signal(current_time, xb, yb)
        self.publish_reference_path(current_time, reference)
        if self.control_cycles % 5 == 0:
            self.publish_real_path(current_time, xb, yb)

        self.control_cycles += 1
        self.traj_index += 1
        self.publish_crossed_waypoints()

    def publish_crossed_waypoints(self):
        while (
            self.next_wp_idx < len(self.waypoint_sample_indices)
            and self.traj_index >= self.waypoint_sample_indices[self.next_wp_idx]
        ):
            self.goal_reached_pub.publish(Bool(data=True))
            self.get_logger().info(
                'Reference crossed waypoint %d at sample %d.'
                % (self.next_wp_idx, self.waypoint_sample_indices[self.next_wp_idx])
            )
            self.next_wp_idx += 1

    def publish_reference_signal(self, current_time, reference):
        message = PointStamped()
        message.header.stamp = current_time
        message.header.frame_id = 'odom'
        message.point.x = float(reference[0])
        message.point.y = float(reference[1])
        self.ref_signal_pub.publish(message)

    def publish_front_point_signal(self, current_time, xb, yb):
        message = PointStamped()
        message.header.stamp = current_time
        message.header.frame_id = 'odom'
        message.point.x = float(xb)
        message.point.y = float(yb)
        self.xb_signal_pub.publish(message)

    def append_path_pose(self, path, current_time, x, y):
        pose = PoseStamped()
        pose.header.stamp = current_time
        pose.header.frame_id = 'odom'
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.w = 1.0
        path.header.stamp = current_time
        path.header.frame_id = 'odom'
        path.poses.append(pose)

    def publish_reference_path(self, current_time, reference):
        self.append_path_pose(self.ref_path, current_time, reference[0], reference[1])
        self.ref_path_pub.publish(self.ref_path)

    def publish_real_path(self, current_time, xb, yb):
        self.append_path_pose(self.real_path, current_time, xb, yb)
        self.real_path_pub.publish(self.real_path)

    def finish_trajectory(self):
        mse, rmse, samples = self.calculate_metrics()
        self.get_logger().info(
            'Trajectory completed: samples=%d, MSE=%.6f m^2, RMSE=%.6f m'
            % (samples, mse, rmse)
        )
        self.publish_stop(repetitions=3)
        self.reset_tracking_state(clear_trajectory=True)

    def calculate_metrics(self):
        sample_count = min(len(self.ref_positions), len(self.real_x), len(self.real_y))
        if sample_count == 0:
            return 0.0, 0.0, 0
        squared_errors = []
        for index in range(sample_count):
            dx = self.real_x[index] - self.ref_positions[index][0]
            dy = self.real_y[index] - self.ref_positions[index][1]
            squared_errors.append(dx * dx + dy * dy)
        mse = sum(squared_errors) / sample_count
        return mse, math.sqrt(mse), sample_count

    def publish_stop(self, repetitions=1):
        stop = Twist()
        for _ in range(repetitions):
            self.cmd_vel_pub.publish(stop)


def main(args=None):
    # Let Python handle SIGINT so the ROS context is still valid for the stop command.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = DecouplingWaypointFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_stop(repetitions=3)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
