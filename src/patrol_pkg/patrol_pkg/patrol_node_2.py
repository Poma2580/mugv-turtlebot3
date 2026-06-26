# !/usr/bin/env/python3
# 编写一个ROS节点，发布巡逻机器人的位置信息

import time
import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose_q(x, y, qz, qw, qx=0.0, qy=0.0, frame_id='map'):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def stamp_pose(navigator, pose):
    pose.header.stamp = navigator.get_clock().now().to_msg()
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()

    # # 改成机器人在 Gazebo 里的真实初始位姿
    # initial_pose = make_pose_q(0.0, 0.0, 0.0, 1.0)
    # navigator.setInitialPose(stamp_pose(navigator, initial_pose))

    navigator.waitUntilNav2Active()

    waypoints = [
        # make_pose_q(1.23, -0.45, 0.707, 0.707),
        # make_pose_q(2.10, 1.00, -0.011, 0.999),
        # make_pose_q(3.71, -0.08, 0.0, 1.0),
        # DQN maps waypoints
         make_pose_q(-1.53, -1.95, 0.99, 0.04),
         make_pose_q(1.68, -1.61, 0.69, 0.72),
         make_pose_q(1.66, 2.09, 0.0, 1.0),
    ]

    while rclpy.ok():
        for i, wp in enumerate(waypoints):
            wp = stamp_pose(navigator, wp)
            print(f'Going to waypoint {i+1}')
            navigator.goToPose(wp)

            start_time = navigator.get_clock().now()

            while not navigator.isTaskComplete():
                if navigator.get_clock().now() - start_time > Duration(seconds=60):
                    navigator.cancelTask()
                    print(f'Waypoint {i+1} timeout, skip it')
                    break
                time.sleep(0.1)

            result = navigator.getResult()

            if result == TaskResult.SUCCEEDED:
                print(f'Reached waypoint {i+1}')
                time.sleep(2.0)
            elif result == TaskResult.FAILED:
                print(f'Failed at waypoint {i+1}')
                break
            elif result == TaskResult.CANCELED:
                print(f'Canceled at waypoint {i+1}')
                time.sleep(1.0)

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
