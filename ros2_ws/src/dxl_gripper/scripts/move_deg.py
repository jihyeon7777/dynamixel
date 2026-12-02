#!/usr/bin/env python3
"""Move the gripper joint (= both motors together) to one angle with a single command.

Usage: ros2 run dxl_gripper move_deg <angle_deg>
0 deg = raw 2048 (after Homing Offset), range -180 .. 180.
"""
import argparse
import math
import sys

from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('angle', type=float, help='target angle [deg]')
    parser.add_argument('--action', default='/gripper_controller/gripper_cmd',
                        help='GripperCommand action name')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not -180.0 <= args.angle <= 180.0:
        parser.error('angle must be within -180 .. 180 deg')

    rclpy.init()
    node = Node('move_deg')
    try:
        client = ActionClient(node, GripperCommand, args.action)
        if not client.wait_for_server(timeout_sec=5.0):
            node.get_logger().error(f'{args.action} not available. Is gripper.launch.py running?')
            return 1

        goal = GripperCommand.Goal()
        goal.command.position = math.radians(args.angle)
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future)
        handle = send_future.result()
        if not handle.accepted:
            node.get_logger().error('goal rejected')
            return 1

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future)
        result = result_future.result().result
        print(f'target {args.angle:.1f} deg -> now {math.degrees(result.position):.1f} deg '
              f'(reached_goal={result.reached_goal}, stalled={result.stalled})')
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
