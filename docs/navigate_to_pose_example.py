#!/usr/bin/env python3
# Priklad klienta pre /navigate_to_pose (nav2_msgs/action/NavigateToPose).
#
#   python3 navigate_to_pose_example.py X Y [YAW] [--cancel-after S] [--frame odom]
#
# Posle ciel v ramci map (--frame odom pre simulaciu bez --lio, napr. caster), kazdu
# sekundu vypise zostavajucu vzdialenost a na konci stav akcie (SUCCEEDED / ABORTED /
# CANCELED) s error_code. S --cancel-after ciel po S sekundach zrusi. Potrebuje ROS 2
# Jazzy a rovnaky RMW a ROS_DOMAIN_ID ako simulacia.
import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw', type=float, nargs='?', default=0.0, help='natocenie [rad]')
    parser.add_argument('--cancel-after', type=float, default=0.0, metavar='S')
    parser.add_argument('--frame', default='map', help='ramec ciela: map (s --lio) | odom')
    args = parser.parse_args()

    rclpy.init()
    node = Node('navigate_to_pose_example')
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    if not client.wait_for_server(timeout_sec=10.0):
        print('/navigate_to_pose nebezi')
        return

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = args.frame
    # stamp ostava 0: Nav2 vezme najnovsiu polohu robota
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2)

    feedback = {}
    future = client.send_goal_async(goal, feedback_callback=lambda m: feedback.update(f=m.feedback))
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if not handle.accepted:
        print('ciel odmietnuty')
        return
    print(f'ciel prijaty: ({args.x:.2f}, {args.y:.2f})')

    result = handle.get_result_async()
    start = last = time.monotonic()
    canceled = False
    while not result.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if args.cancel_after and not canceled and now - start > args.cancel_after:
            print('rusim ciel')
            handle.cancel_goal_async()
            canceled = True
        if now - last >= 1.0 and 'f' in feedback:
            last = now
            print(f'  zostava {feedback["f"].distance_remaining:.2f} m, '
                  f'zotavenia {feedback["f"].number_of_recoveries}')

    r = result.result()
    print(f'{STATUS.get(r.status, r.status)} error_code={r.result.error_code} '
          f'{r.result.error_msg} po {time.monotonic() - start:.1f} s')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
