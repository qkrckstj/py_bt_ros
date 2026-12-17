"""Robot-local Nav2 endpoint. stdout is reserved for the SSH protocol."""
import math
import json
import os
from pathlib import Path
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from . import EXIT_ARRIVAL_RADIUS
from .paired import Channel, TIMEOUT, valid_pose
from .phase2_preparation import Phase2Preparation, map_pose
from .prepare_mixed import PrepareMixed
from .sensors import read_real_pose


class Receiver:
    def __init__(self, node):
        self.node = node
        self.nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.bt = node.create_client(GetState, '/bt_navigator/get_state')
        self.check = None
        self.next_check = 0.
        self.active_until = 0.
        self.bt_status = '최초 응답 대기'
        self.plan = Phase2Preparation(node, '/navigate_to_pose')
        self.version = None
        self.handle = self.request = self.result = None
        self.state = 'preparing'
        self.problem = ''
        self.goal = None
        self.deadline = math.inf
        self.cancel_sent = False
        self.next_log = 0.

    def nav_problem(self, now):
        # Retry dropped GetState responses inside the existing 3 s validity
        # window. A retry never refreshes the last confirmed active state.
        if self.check is not None:
            if self.check.done():
                try:
                    state = self.check.result().current_state
                except Exception as exc:
                    self.bt_status = f'조회 실패 ({exc})'
                else:
                    self.active_until = now + 3. if state.id == 3 else 0.
                    self.bt_status = (f'상태 {state.label} ({state.id})' if state.id != 3
                                      else '마지막 활성 응답 만료')
                self.check = None
            elif now >= self.next_check:
                self.check.cancel()
                self.check = None
                self.bt_status = '상태 응답 시간 초과'
        if self.check is None and now >= self.next_check:
            if self.bt.service_is_ready():
                self.check = self.bt.call_async(GetState.Request())
                self.next_check = now + 1.
            else:
                self.bt_status = 'get_state 서비스 미연결'
        if not self.nav.server_is_ready():
            return '실물 /navigate_to_pose 액션 서버 미연결'
        if now >= self.active_until:
            return f'실물 /bt_navigator {self.bt_status}'
        return ''

    def health(self, now):
        nav_problem = self.nav_problem(now)
        node = self.node
        reading, problem = read_real_pose(node.buffer, node.base, node.wall.now())
        if not reading:
            return problem
        if not node.frames or not -.1 <= (node.wall.now().nanoseconds -
                                          node.frames[-1][0].nanoseconds) / 1e9 <= .8:
            return '실물 LiDAR 갱신 대기'
        if nav_problem:
            return nav_problem
        self.pose = reading[1]
        if self.version is None:
            if self.plan.pose is None:
                return '실물 출발 자세 수신 대기'
            if self.plan.pose_problem(self.pose):
                reference = self.plan.pose
                distance = math.dist(self.pose[:2], reference[:2])
                angle = abs(math.degrees(math.remainder(self.pose[2]-reference[2], math.tau)))
                return f'준비 후 실물 자세 변화 {distance:.2f}m, {angle:.1f}°. paired 준비를 다시 실행하세요.'
            self.plan.check(now, '')
            return self.plan.path_problem()
        return ''

    def stop(self, reason):
        self.problem = self.problem if self.state == 'failed' else reason
        self.state = 'failed'
        self.plan.cancel_check()
        if self.handle is not None and not self.cancel_sent:
            self.handle.cancel_goal_async()
            self.cancel_sent = True
        if self.handle is None and self.request is None:
            self.state = 'stopped'

    def poll_action(self, now):
        if self.request is not None and self.request.done():
            handle = self.request.result()
            self.request = None
            if not handle.accepted:
                self.stop('실물 Nav2가 목표를 거절했습니다.')
                return
            self.handle = handle
            self.result = handle.get_result_async()
            if self.state == 'failed':
                self.stop(self.problem)
            else:
                self.state = 'moving'
        if self.result is not None and self.result.done():
            status = self.result.result().status
            self.handle = self.result = None
            if self.state == 'failed':
                self.state = 'stopped'
            elif status != GoalStatus.STATUS_SUCCEEDED:
                self.stop(f'실물 Nav2 목표 실패 (status={status})')
            else:
                self.state = 'settling'
                self.deadline = now + 2.
        if self.state == 'settling' and math.dist(self.pose[:2], self.goal[:2]) <= EXIT_ARRIVAL_RADIUS:
            self.state = 'arrived'
            self.deadline = math.inf
        if now > self.deadline and self.state not in ('failed', 'stopped'):
            self.stop('실물 목표 도착 확인 시간 초과')

    def log_progress(self, now):
        if self.state not in ('received', 'moving', 'settling', 'arrived') or now < self.next_log:
            return
        distance = math.dist(self.pose[:2], self.goal[:2])
        yaw_error = math.degrees(math.remainder(self.goal[2] - self.pose[2], math.tau))
        self.node.get_logger().info(
            f'실물 명령 {self.version} {self.state} | 목표 ({self.goal[0]:.3f}, {self.goal[1]:.3f}) '
            f'| 남은 거리 {distance*100:.1f}cm | 목표 방향 오차 {yaw_error:+.1f}°')
        self.next_log = math.inf if self.state == 'arrived' else now + 2.

    def send_goal(self, now):
        action = NavigateToPose.Goal()
        action.pose = map_pose(*self.goal)
        if self.doorway:
            tree = Path(__file__).resolve().parents[2] / 'scripts' / 'paired_door.xml'
            if not tree.is_file():
                self.stop('문 앞 Nav2 설정 없음. 리모 준비 터미널부터 다시 실행하세요.')
                return
            action.behavior_tree = str(tree)
        self.next_log = 0.
        self.request = self.nav.send_goal_async(action)
        self.deadline = now + 180.
        self.state = 'received'

    def update(self, packet, now):
        if packet.get('stop'):
            self.stop('정지 요청 수신')
        if self.state not in ('failed', 'stopped'):
            self.problem = self.health(now)
            if self.version is None:
                self.state = 'preparing' if self.problem else 'ready'
            elif self.problem:
                self.stop(self.problem)
        self.poll_action(now)
        if 'goal' in packet:
            goal, version = packet['goal'], packet['version']
            if (not valid_pose(goal) or type(version) is not int or version <= (self.version or 0)
                    or self.state not in ('ready', 'arrived') or self.problem):
                self.stop(self.problem or '실물 목표 순서 또는 자세 오류')
                return
            self.goal, self.version = goal, version
            self.doorway = packet.get('doorway') is True
            if self.doorway:
                # Recheck each gate leg, including the pullout, from the live TF.
                self.plan.capture(self.pose, goal[:2])
                self.state = 'checking'
                self.deadline = now + 10.
            else:
                self.send_goal(now)
        if self.state == 'checking':
            self.plan.check(now, '')
            if self.plan.failure:
                self.stop(self.plan.failure)
            elif self.plan.checked:
                if self.plan.pose_problem(self.pose):
                    self.stop('경로 확인 중 실물 자세 변경')
                else:
                    self.send_goal(now)
        self.log_progress(now)

    def serve(self, channel):
        seq = 0
        deadline = time.monotonic() + 12.
        try:
            while rclpy.ok():
                rclpy.spin_once(self.node, timeout_sec=.025)
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError('노트북 연결 시간 초과')
                packet = channel.receive()
                if packet is None:
                    continue
                seq += 1
                if packet['seq'] != seq:
                    raise ValueError('명령 순서 오류')
                if seq == 1:
                    if not valid_pose(packet['prepare']) or 'goal' in packet:
                        raise ValueError('잘못된 준비 요청')
                    self.plan.capture(packet['prepare'], packet['target'])
                deadline = now + TIMEOUT
                self.update(packet, now)
                channel.send(seq=seq, version=self.version, state=self.state, problem=self.problem,
                             gate=True)
                if self.state == 'stopped':
                    return
        finally:
            # A lost SSH session can race a pending Nav2 acceptance.
            self.stop('연결 종료')
            until = time.monotonic() + 6.
            while rclpy.ok() and self.state != 'stopped' and time.monotonic() < until:
                rclpy.spin_once(self.node, timeout_sec=.05)
                self.poll_action(time.monotonic())
            if self.state != 'stopped':
                print('실물 취소 확인 시간 초과', file=sys.stderr)


def main():
    out = os.dup(1)
    os.dup2(2, 1)
    rclpy.init()
    node = PrepareMixed(merge=True)
    try:
        if sys.argv[1] == 'capture':
            pose = node.capture(45)
            os.write(out, (json.dumps(pose, allow_nan=False) + '\n').encode())
        elif sys.argv[1] == 'serve':
            Receiver(node).serve(Channel(0, out))
    except (RuntimeError, OSError, ValueError) as exc:
        print(f'리모 연결 종료: {exc}', file=sys.stderr)
        raise SystemExit(1) from None
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        os.close(out)


if __name__ == '__main__':
    main()
