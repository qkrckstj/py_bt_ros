"""Ordered door tasks. Hardware-specific commands and route remain in YAML."""
import math


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def pending(cfg):
    missing = [f'{key}.argv' for key in ('door_start', 'door_grasp', 'doll_start', 'fire_start')
               if not cfg[key]['argv']]
    if not cfg['right_detour']:
        missing.append('right_detour')
    return missing


def validate(cfg, live=False):
    if not isinstance(cfg, dict):
        raise ValueError('설정 파일에는 사전 형식이 필요합니다.')
    if not isinstance(cfg.get('robot_host'), str) or not cfg['robot_host'].strip():
        raise ValueError('robot_host를 확인하세요.')
    approach = cfg.get('approach', {})
    for key in ('distance_m', 'speed_m_s', 'time_allowance_s'):
        if not finite(approach.get(key)) or approach[key] <= 0:
            raise ValueError(f'approach.{key}는 양수여야 합니다.')
    for key in ('door_start', 'door_grasp', 'doll_start', 'fire_start'):
        command = cfg.get(key)
        if (not isinstance(command, dict) or not isinstance(command.get('argv'), list)
                or any(not isinstance(a, str) or not a.strip() for a in command['argv'])):
            raise ValueError(f'{key}.argv에는 실행 파일과 인자의 목록이 필요합니다.')
        if key != 'door_grasp' and command['argv']:
            argv = command['argv']
            if (len(argv) != 3 or argv[0] != '/usr/bin/python3' or not argv[1].startswith('~/')
                    or not argv[1].endswith('/arm_pose.py') or argv[2] != key.split('_')[0]):
                raise ValueError(f'{key}: BT 준비자세 명령을 확인하세요.')
        if command.get('cwd') is not None and (
                not isinstance(command['cwd'], str) or not command['cwd'].strip()):
            raise ValueError(f'{key}.cwd를 확인하세요.')
        if 'success_marker' in command and (
                not isinstance(command['success_marker'], str) or not command['success_marker'].strip()):
            raise ValueError(f'{key}.success_marker를 확인하세요.')
    route = cfg.get('right_detour')
    if route != [] and (not isinstance(route, dict)
                        or not finite(route.get('leg_m')) or route['leg_m'] <= 0
                        or not isinstance(route.get('goal_file'), str)
                        or not route['goal_file'].strip()):
        raise ValueError('right_detour의 leg_m, goal_file을 확인하세요.')
    # Used only for the RViz door marker.
    pose = cfg.get('door_goal')
    if not isinstance(pose, dict) or not all(finite(pose.get(k)) for k in ('x', 'y', 'yaw_deg')):
        raise ValueError('door_goal: x, y, yaw_deg를 확인하세요.')
    if live and pending(cfg):
        raise ValueError('아직 미설정: ' + ', '.join(pending(cfg)))


class Mission:
    def __init__(self, cfg, io):
        self.cfg, self.io = cfg, io

    def approach_door(self):
        # Wait for the completed base action before starting any arm planning.
        self.io.drive_on_heading(self.cfg['approach'])

    def door_start(self):
        self.io.pose(self.cfg['door_start'])

    def grasp_door(self):
        self.io.command('door_grasp', self.cfg['door_grasp'])

    def joint1_torque_off(self):
        self.io.joint1_torque(False)

    def turn_reverse(self):
        self.io.turn_reverse()

    def joint1_torque_on(self):
        self.io.joint1_torque(True)

    def doll_start(self):
        self.io.pose(self.cfg['doll_start'])

    def pre_detour_backup(self):
        self.io.motion('pre_detour_backup', None)

    def detour_right(self):
        entry={'frame':'odom', 'route':'entry_odom.json'}
        self.io.pose(self.cfg['fire_start'], ('door_detour', entry))

    def move_to_candle2(self):
        self.io.move_to_candle2()

    def extinguish(self):
        self.io.task('extinguish')

    def fold_for_travel(self):
        self.io.pose(self.cfg['doll_start'])

    def move_to_doll(self):
        self.io.task('move_to_doll')

    def doll_home(self):
        self.io.task('doll_home')

    def grasp_doll(self):
        self.io.task('grasp_doll')

    def fold_after_doll(self):
        self.io.task('doll_home')

    def return_to_start(self):
        self.io.task('return_to_start')
