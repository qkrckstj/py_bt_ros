import json
import math
import sys

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint


def make_goal(batch):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = batch['names']
    previous_ns = 0
    for item in batch['points']:
        stamp = item['time_from_start']
        ns = stamp['sec'] * 10**9 + stamp['nanosec']
        if ns <= previous_ns:
            raise ValueError('trajectory times must increase')
        point = JointTrajectoryPoint()
        point.positions = item['positions']
        point.time_from_start = Duration(**stamp)
        goal.trajectory.points.append(point)
        previous_ns = ns
    if not previous_ns:
        raise ValueError('empty trajectory')
    if 'gripper_joint_1' in batch['names']:
        tolerance = JointTolerance(name='gripper_joint_1', position=-1.0)
        goal.path_tolerance.append(tolerance)
        goal.goal_tolerance.append(tolerance)
    goal.goal_time_tolerance = Duration(sec=1)
    return goal, previous_ns / 1e9


def main():
    rclpy.init()
    node = rclpy.create_node('ft69_pick_trajectory')
    try:
        client = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        if not client.wait_for_server(timeout_sec=7):
            raise RuntimeError('trajectory server unavailable')
        print('READY', flush=True)
        for line in sys.stdin:
            goal, duration = make_goal(json.loads(line))
            peak = 0.0

            def feedback(message):
                nonlocal peak
                data = message.feedback
                for name, error in zip(data.joint_names, data.error.positions):
                    if name != 'gripper_joint_1':
                        peak = max(peak, abs(math.degrees(error)))

            sent = client.send_goal_async(goal, feedback_callback=feedback)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=3)
            handle = sent.result() if sent.done() else None
            if handle is None or not handle.accepted:
                raise RuntimeError('trajectory not accepted')
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result, timeout_sec=duration + 4)
            if not result.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=2)
                raise RuntimeError('trajectory timed out')
            reply = result.result()
            print(json.dumps(dict(status=reply.status, code=reply.result.error_code,
                                  message=reply.result.error_string, peak_deg=round(peak, 2))), flush=True)
            if reply.status != 4 or reply.result.error_code != 0:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
