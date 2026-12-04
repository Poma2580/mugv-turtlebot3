#!/usr/bin/env python3
"""Serve offline waypoint sequences from the existing patrol YAML files."""

import os

import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_interfaces.srv import GetWaypoints


class OfflineWaypointServer(Node):
    """Load a static waypoint file once and expose it through a relative service."""

    def __init__(self):
        super().__init__('offline_waypoint_server')
        self.declare_parameter('waypoint_file', '')
        self.waypoint_file = self.get_parameter('waypoint_file').value
        self.waypoints = self.load_waypoints(self.waypoint_file)
        self.service = self.create_service(
            GetWaypoints, 'get_waypoints', self.get_waypoints_callback
        )

        if self.waypoints:
            self.get_logger().info(
                'Loaded %d waypoints from %s' % (len(self.waypoints), self.waypoint_file)
            )
        else:
            self.get_logger().error(
                'No valid waypoints loaded from %s' % (self.waypoint_file or '<empty path>')
            )

    def load_waypoints(self, path):
        if not path or not os.path.isfile(path):
            self.get_logger().error('Waypoint file does not exist: %s' % path)
            return []

        try:
            with open(path, 'r', encoding='utf-8') as yaml_file:
                data = yaml.safe_load(yaml_file) or {}
        except (OSError, yaml.YAMLError) as error:
            self.get_logger().error('Unable to read waypoint file %s: %s' % (path, error))
            return []

        raw_waypoints = data.get('waypoints_m', data.get('waypoints'))
        if not isinstance(raw_waypoints, list) or not raw_waypoints:
            self.get_logger().error('YAML must contain a non-empty waypoints_m or waypoints list')
            return []

        points = []
        try:
            for raw_point in raw_waypoints:
                if not isinstance(raw_point, (list, tuple)) or len(raw_point) < 2:
                    raise ValueError('each waypoint must contain x and y')
                points.append(Point(x=float(raw_point[0]), y=float(raw_point[1]), z=0.0))
        except (TypeError, ValueError) as error:
            self.get_logger().error('Invalid waypoint in %s: %s' % (path, error))
            return []
        return points

    def get_waypoints_callback(self, _request, response):
        if not self.waypoints:
            response.success = False
            response.message = 'No valid waypoint sequence is available'
            return response

        response.waypoints = self.waypoints
        response.success = True
        response.message = 'Returned %d waypoints' % len(self.waypoints)
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = OfflineWaypointServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
