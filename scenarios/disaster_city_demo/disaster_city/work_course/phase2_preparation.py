"""Validate the prepared physical start with Nav2's path planner."""

import math
import os

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient

from . import EXIT_ARRIVAL_RADIUS


def map_pose(x, y, yaw):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.pose.position.x = x
    message.pose.position.y = y
    message.pose.orientation.z = math.sin(yaw / 2)
    message.pose.orientation.w = math.cos(yaw / 2)
    return message


class Phase2Preparation:
    def __init__(self, node, navigation_action):
        namespace = navigation_action.rstrip('/').rpartition('/')[0]
        planner = os.getenv('COURSE_REAL_PLAN', namespace + '/compute_path_to_pose')
        self.client = ActionClient(node, ComputePathToPose, planner)
        self.pose = None
        self.target = None
        self.checked = False
        self.failure = ''
        self.request = None
        self.result = None
        self.handle = None
        self.deadline = None

    def capture(self, pose, target=None):
        self.cancel_check()
        self.pose = pose
        self.target = target
        self.checked = False
        self.failure = ''

    def cancel_check(self):
        if self.handle is not None:
            self.handle.cancel_goal_async()
        self.request = self.result = self.handle = self.deadline = None

    def check(self, now, fleet_problem):
        if self.deadline is not None and now >= self.deadline:
            self.cancel_check()
            self.failure = '실물 Nav2의 출구 경로 응답 시간 초과. 다시 준비를 요청하세요.'
        if fleet_problem or not self.pose or not self.target:
            return
        if self.checked or self.failure or self.deadline is not None or not self.client.server_is_ready():
            return
        goal = ComputePathToPose.Goal()
        goal.start = map_pose(*self.pose)
        heading = math.atan2(self.target[1] - self.pose[1], self.target[0] - self.pose[0])
        goal.goal = map_pose(*self.target, heading)
        goal.use_start = True
        self.deadline = now + 8.
        self.request = self.client.send_goal_async(goal)
        self.request.add_done_callback(self.goal_accepted)

    def goal_accepted(self, future):
        handle = future.result() if future.exception() is None else None
        if future is not self.request:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self.cancel_check()
            self.failure = '실물 Nav2가 출구 경로 계산을 거절했습니다. 다시 준비를 요청하세요.'
            return
        self.handle = handle
        self.result = handle.get_result_async()
        self.result.add_done_callback(self.path_received)

    def path_received(self, future):
        if future is not self.result:
            return
        result = future.result() if future.exception() is None else None
        self.request = self.result = self.handle = self.deadline = None
        if not result or result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            self.failure = '저장한 실물 자세에서 출구 경유지까지 Nav2 경로가 없습니다. 다시 준비를 요청하세요.'
            return
        endpoint = result.result.path.poses[-1].pose.position
        self.checked = math.dist((endpoint.x, endpoint.y), self.target) <= EXIT_ARRIVAL_RADIUS
        if not self.checked:
            self.failure = '계산한 경로가 출구 경유지까지 닿지 않습니다. 다시 준비를 요청하세요.'

    def pose_problem(self, live_pose):
        if self.pose is None:
            return '실물 출발 자세가 저장되지 않았습니다. /disaster/phase2/prepare를 호출하세요.'
        x, y, yaw = live_pose
        if (math.dist((x, y), self.pose[:2]) > .15
                or abs(math.remainder(yaw - self.pose[2], math.tau)) > math.radians(25)):
            return '준비한 뒤 실물 자세가 바뀌었습니다. /disaster/phase2/prepare를 다시 호출하세요.'
        return ''

    def path_problem(self):
        if self.checked:
            return ''
        if self.failure:
            return self.failure
        if self.target is None:
            return '실물 출발 자세에서 확인할 출구 경유지를 찾지 못했습니다.'
        if not self.client.server_is_ready():
            return '실물 Nav2 출구 경로 계산 서버 미연결.'
        return '출구 경유지까지 실물 Nav2 경로 확인 중.'
