"""Executed inside the OMX Jazzy container. Only motor 11 (joint1) is written."""
import math
import os
import signal
import sys
import threading
import time

MOTOR_ID = 11
PREFIX = '/dynamixel_hardware_interface'


def change_joint1(io, enabled):
    expected = int(enabled)
    if io.read_torque() == expected:
        print(f'joint1 ID {MOTOR_ID}: torque already {"ON" if enabled else "OFF"}', flush=True)
        return
    if enabled:
        # Base motion has changed the passive joint's angle. Replace the old
        # controller target with its measured angle before applying torque.
        io.align_current_goal()
    io.write_torque(expected)
    io.confirm_torque(expected)
    print(f'joint1 ID {MOTOR_ID}: torque {"ON" if enabled else "OFF"} confirmed', flush=True)


class Joint1Torque:
    def __init__(self):
        import rclpy
        from dynamixel_interfaces.srv import GetDataFromDxl, SetDataToDxl
        from rcl_interfaces.srv import GetParameters
        from rclpy.signals import SignalHandlerOptions
        self.ros = rclpy
        self.get_type, self.set_type, self.params_type = GetDataFromDxl, SetDataToDxl, GetParameters
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('door_bt_joint1_torque')
        self.get = self.node.create_client(GetDataFromDxl, PREFIX + '/get_dxl_data')
        self.set = self.node.create_client(SetDataToDxl, PREFIX + '/set_dxl_data')
        self.params = self.node.create_client(GetParameters, '/arm_controller/get_parameters')
        self.action = None
        self.position = None

    def observe(self, message):
        if 'joint1' in message.name:
            value = message.position[message.name.index('joint1')]
            if math.isfinite(value):
                self.position = value

    def wait(self, future, seconds=5):
        self.ros.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError('joint1 서비스 또는 컨트롤러 응답 시간 초과')
        return future.result()

    def ready(self):
        for client in (self.get, self.set, self.params):
            if not client.wait_for_service(timeout_sec=6):
                raise RuntimeError('joint1 torque 서비스 없음')
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=0.05)
        req = self.params_type.Request(names=['allow_partial_joints_goal'])
        response = self.wait(self.params.call_async(req))
        if not response.values or not response.values[0].bool_value:
            raise RuntimeError('arm_controller의 단일 조인트 목표 지원이 필요합니다.')

    def read_torque(self):
        for _ in range(3):
            req = self.get_type.Request(id=MOTOR_ID, item_name='Torque Enable', timeout_sec=2.0)
            response = self.wait(self.get.call_async(req))
            if response is not None and response.result:
                return int(response.item_data)
        raise RuntimeError('joint1 Torque Enable 읽기 실패')

    def write_torque(self, value):
        # Per-motor service: never use set_dxl_torque, which affects all motors.
        req = self.set_type.Request(id=MOTOR_ID, item_name='Torque Enable', item_data=value)
        response = self.wait(self.set.call_async(req))
        if response is None or not response.result:
            raise RuntimeError('joint1 Torque Enable 쓰기 실패')

    def confirm_torque(self, expected):
        end = time.monotonic() + 4
        while time.monotonic() < end:
            if self.read_torque() == expected:
                return
            self.ros.spin_once(self.node, timeout_sec=0.05)
        raise RuntimeError(f'joint1 실제 Torque Enable이 {expected}로 바뀌지 않았습니다.')

    def align_current_goal(self):
        from action_msgs.msg import GoalStatus
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectoryPoint
        if self.action is None:
            self.action = ActionClient(self.node, FollowJointTrajectory,
                                       '/arm_controller/follow_joint_trajectory')
            self.node.create_subscription(JointState, '/joint_states', self.observe,
                                          qos_profile_sensor_data)
        if not self.action.wait_for_server(timeout_sec=6):
            raise RuntimeError('OMX trajectory 액션 없음')
        self.position = None
        end = time.monotonic() + 3
        while self.position is None and time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=0.05)
        if self.position is None:
            raise RuntimeError('joint1 실측 위치 없음')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint1']
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[self.position], time_from_start=Duration(nanosec=200_000_000))]
        goal.goal_time_tolerance = Duration(sec=1)
        handle = self.wait(self.action.send_goal_async(goal))
        if handle is None or not handle.accepted:
            raise RuntimeError('joint1 현재 각도 유지 목표 거절')
        result = handle.get_result_async()
        try:
            response = self.wait(result)
            if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
                raise RuntimeError('joint1 현재 각도 목표 동기화 실패')
        finally:
            if not result.done():
                self.wait(handle.cancel_goal_async())

    def close(self):
        if self.action is not None:
            self.action.destroy()
        self.node.destroy_node()
        self.ros.shutdown()


def interrupt(*_):
    raise KeyboardInterrupt


def watch_connection():
    if not os.read(0, 1):
        os.kill(os.getpid(), signal.SIGINT)


def main(mode):
    if mode not in ('check', 'on', 'off'):
        raise ValueError('expected check, on, or off')
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    if mode != 'check':
        threading.Thread(target=watch_connection, daemon=True).start()
    io = Joint1Torque()
    try:
        io.ready()
        if mode == 'check':
            print(f'joint1 ID {MOTOR_ID}: Torque Enable={io.read_torque()} (read only)', flush=True)
        else:
            change_joint1(io, mode == 'on')
    finally:
        io.close()


if __name__ == '__main__':
    try:
        main(sys.argv[1])
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as exc:
        print(f'joint1 torque 실패: {exc}', file=sys.stderr)
        sys.exit(1)
