# !/usr/bin/env/python3
# 编写一个ROS节点，发布巡逻机器人的位置信息

import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

def make_pose_q(x, y, qz, qw, qx=0.0, qy=0.0,frame_id='map'):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = rclpy.clock.Clock().now().to_msg()

    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0

    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()

    navigator.waitUntilNav2Active()

    waypoints = [
        make_pose_q(1.23, -0.45, 0.707, 0.707),
        make_pose_q(2.10, -0.30, 1.000, 0.000),
        make_pose_q(2.05, -1.20, -0.707, 0.707),
    ]

    while rclpy.ok():
        for i, wp in enumerate(waypoints):
            print(f'Going to waypoint {i+1}')
            navigator.goToPose(wp)

            while not navigator.isTaskComplete():
                pass

            result = navigator.getResult()

            if result == TaskResult.SUCCEEDED:
                print(f'Reached waypoint {i+1}')
                time.sleep(2.0)
            elif result == TaskResult.FAILED:
                print(f'Failed at waypoint {i+1}')
                break
            elif result == TaskResult.CANCELED:
                print('Task canceled')
                navigator.lifecycleShutdown()
                rclpy.shutdown()
                return

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()