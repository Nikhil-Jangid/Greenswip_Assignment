#!/usr/bin/env python3
"""Module C: 3-waypoint mission with a /pause_nav abort, using the Nav2 Simple Commander.

Run alongside the mock Nav2 server (see README). Publishing True on /pause_nav
(std_msgs/Bool) during the mission cancels the active task immediately and logs a
warning; the node then reports the final result and exits.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import Bool

# Mission in the map frame: (x [m], y [m], yaw [rad]). Consecutive waypoints are about
# 2 m apart, i.e. well over the vehicle's 1.2 m minimum turning radius.
WAYPOINTS = [
    (2.0, 0.0, 0.0),
    (3.5, 1.5, math.pi / 2),
    (2.0, 3.0, math.pi),
]


def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()
    log = navigator.get_logger()

    # Deliberately NOT calling navigator.waitUntilNav2Active(): it waits for the
    # lifecycle-managed amcl and bt_navigator nodes, which the mock server does not
    # provide, so it would block forever. followWaypoints() itself waits for the
    # 'follow_waypoints' action server.

    state = {'abort_requested': False, 'cancel_sent': False}

    def request_cancel():
        # Non-blocking cancel request. BasicNavigator.cancelTask() spins the node
        # internally, so it must not be called from inside a subscription callback.
        if navigator.goal_handle is not None and not state['cancel_sent']:
            navigator.goal_handle.cancel_goal_async()
            state['cancel_sent'] = True

    def on_pause(msg: Bool):
        if msg.data and not state['abort_requested']:
            state['abort_requested'] = True
            log.warn('/pause_nav received True: aborting the active navigation task')
            request_cancel()

    # The subscription lives on the navigator node, so it is serviced every time the
    # navigator spins (isTaskComplete() spins it for up to 0.1 s per call).
    navigator.create_subscription(Bool, '/pause_nav', on_pause, 10)

    poses = [make_pose(navigator, *wp) for wp in WAYPOINTS]
    log.info('Starting mission: ' + ', '.join(f'({x:.1f}, {y:.1f})' for x, y, _ in WAYPOINTS))
    if not navigator.followWaypoints(poses):
        log.error('Waypoint mission was rejected')
        rclpy.shutdown()
        return

    # A pause received while the goal was still being sent is handled here.
    if state['abort_requested']:
        request_cancel()

    while not navigator.isTaskComplete():
        pass  # isTaskComplete() spins the navigator node: /pause_nav is processed here

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        log.info('Mission complete: all 3 waypoints reached')
    elif result == TaskResult.CANCELED:
        log.warn('Mission aborted: navigation task canceled via /pause_nav')
    else:
        log.error(f'Mission failed with result: {result}')

    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
