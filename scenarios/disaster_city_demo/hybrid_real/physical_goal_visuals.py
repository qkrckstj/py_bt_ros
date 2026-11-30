"""Read-only physical goal display, including explicitly inactive last goals."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String


class PhysicalGoalVisuals(Node):
    def __init__(self):
        super().__init__('hybrid_physical_goal_visuals')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/hybrid/physical_goal_markers', qos)
        self.subscription = self.create_subscription(String, '/hybrid/mission_status', self.receive, qos)
        self.status = {}
        self.received = 0.
        self.create_timer(.5, self.publish)

    def receive(self, message):
        self.status = json.loads(message.data)
        self.received = time.monotonic()

    def publish(self):
        state = self.status
        team = state.get('bt', {})
        task = team.get('active', {}).get('robot1')
        active = bool(task and not task.get('cancel_requested'))
        if task is None:
            task = next((h for h in reversed(team.get('history', [])) if h.get('robot') == 'robot1'), None)
        physical = state.get('physical_connection') or {}
        stale = time.monotonic() - self.received > 2.
        if stale:
            reason = 'STATUS STALE'
        elif physical.get('reference_fault'):
            reason = 'STOPPED: POSE JUMP LATCHED'
        else:
            reason = state.get('readiness', {}).get('robot1', {}).get('reason', 'WAITING')
        markers = [Marker(action=Marker.DELETEALL)]

        def marker(index, kind, xy, text=''):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'physical_robot_goal'
            m.id = index
            m.type = kind
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y = map(float, xy[:2])
            m.pose.position.z = .35
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b = (1., .2, .2) if active and not stale else (.65, .55, .55)
            m.color.a = 1.
            m.text = text
            markers.append(m)
            return m

        if task and task.get('goal'):
            goal = task['goal']
            arrow = marker(0, Marker.ARROW, goal)
            arrow.pose.orientation.z = math.sin(goal[2] / 2)
            arrow.pose.orientation.w = math.cos(goal[2] / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = .8, .18, .18
            label = 'REAL robot1 GOAL' if active else 'REAL robot1 LAST GOAL (INACTIVE)'
            text = marker(1, Marker.TEXT_VIEW_FACING, goal, label)
            text.pose.position.z = .85
            text.scale.z = .27
        position = state.get('robot_positions', {}).get('robot1')
        if position:
            text = marker(2, Marker.TEXT_VIEW_FACING, position, reason)
            text.pose.position.z = 1.15
            text.scale.z = .24
        self.publisher.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = PhysicalGoalVisuals()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
