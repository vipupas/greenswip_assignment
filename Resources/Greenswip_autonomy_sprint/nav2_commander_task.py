#!/usr/bin/env python3
import rclpy
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_waypoint(navigator: BasicNavigator, x: float, y: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose


def main():
    rclpy.init()
    # Implement your BasicNavigator waypoint execution and /pause_nav interrupt handler here
    navigator = BasicNavigator()

    # Track /pause_nav interrupt state
    pause_requested = {'flag': False}

    def pause_callback(msg: Bool):
        if msg.data and not pause_requested['flag']:
            pause_requested['flag'] = True
            navigator.get_logger().warn(
                'PAUSE_NAV RECEIVED (True): Immediately aborting active navigation task!'
            )
            navigator.cancelTask()

    # BasicNavigator inherits from rclpy.node.Node, so we can subscribe directly on it
    navigator.create_subscription(Bool, '/pause_nav', pause_callback, 10)

    # Define 3 waypoints in the 'map' frame
    waypoints = [
        make_waypoint(navigator, 2.0, 0.0),
        make_waypoint(navigator, 4.0, 2.0),
        make_waypoint(navigator, 2.0, 4.0),
    ]

    navigator.get_logger().info('Sending 3-waypoint mission to follow_waypoints...')
    navigator.followWaypoints(waypoints)

    # Monitor mission progress and spin callbacks to catch /pause_nav
    while not navigator.isTaskComplete():
        rclpy.spin_once(navigator, timeout_sec=0.1)
        if pause_requested['flag']:
            break

    result = navigator.getResult()
    if pause_requested['flag'] or result == TaskResult.CANCELED:
        navigator.get_logger().warn('Navigation mission ABORTED via /pause_nav.')
    elif result == TaskResult.SUCCEEDED:
        navigator.get_logger().info('Navigation mission SUCCEEDED: All 3 waypoints reached.')
    else:
        navigator.get_logger().error(f'Navigation mission ended with result: {result}')

    navigator.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()