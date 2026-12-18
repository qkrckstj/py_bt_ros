"""Move the follower to the doll ACT start pose in checked segments."""
import argparse
import json
import math
import subprocess
from pathlib import Path

import yaml

NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1")
TRACK_TOL = 5.0
MAX_STEP = 30.0
# OMX joint3 upper command limit, in degrees (Dynamixel ticks about 2048).
J3_MAX = (3139 - 2048) * 360 / 4096


def ros(command, *args, timeout=12):
    return subprocess.check_output(
        ["docker", "exec", "open_manipulator", "bash", "-ic", command, "omx", *args],
        text=True, timeout=timeout,
    )


def degrees_by_name(values):
    angles = [math.degrees(values[name]) for name in NAMES]
    if not all(map(math.isfinite, angles)):
        raise SystemExit("중단: 잘못된 관절값")
    return angles


def current():
    msg = next(yaml.safe_load_all(ros(
        "timeout 8 ros2 topic echo /joint_states --once --qos-reliability best_effort"
    )))
    return degrees_by_name(dict(zip(msg["name"], msg["position"])))


def check_leader():
    lines = [s.strip() for s in ros("ros2 topic info /leader/joint_trajectory -v").splitlines()]
    if "Publisher count: 0" not in lines or "Node name: arm_controller" not in lines:
        raise SystemExit("중단: 다른 명령 발행기가 있거나 팔로워가 준비되지 않았습니다.")


def distance(a, b):
    return max(abs(x-y) for x, y in zip(a, b))


def planner(start, end, *flags):
    command = (
        'desc=$(ros2 pkg prefix --share open_manipulator_description) && '
        'cfg=$(ros2 pkg prefix --share open_manipulator_moveit_config) && '
        'exec /workspace/omx_fire_home/fire_return_v1 "$desc/urdf/omx_f/omx_f.urdf" '
        '"$cfg/config/omx_f/omx_f.srdf" "$@"'
    )
    return ros(command, *map(str, start + end), *flags, timeout=45).splitlines()


def check_segment(start, end):
    if distance(start, end) > MAX_STEP or "FIRE_LINE_OK" not in planner(start, end, "--check-line"):
        raise SystemExit("중단: 실측 자세에서 다음 구간까지의 경로 확인 실패")


def plan(start, goal):
    stages = []
    previous = start
    for line in planner(start, goal):
        if not line.startswith("FIRE_STAGE "):
            continue
        end = list(map(float, line.split()[1:]))
        if len(end) != len(NAMES) or not all(map(math.isfinite, end)):
            raise SystemExit("중단: 경로 계산값 오류")
        # Leave room for measured tracking error without crossing the 30-degree limit.
        pieces = max(1, math.ceil(distance(previous, end) / (MAX_STEP - TRACK_TOL)))
        for k in range(1, pieces + 1):
            stages.append([a + (b-a)*k/pieces for a,b in zip(previous, end)])
        previous = end
    if not stages or distance(stages[-1], goal) > 1e-5:
        raise SystemExit("중단: 목표까지 경로 없음")
    return stages


def send_segment(start, end):
    seconds = max(3, math.ceil(distance(start, end) / 4))
    goal = {"trajectory": {"joint_names": NAMES, "points": [{
        "positions": list(map(math.radians, end)), "time_from_start": {"sec": seconds}
    }]}}
    reply = ros('ros2 action send_goal /arm_controller/follow_joint_trajectory '
                'control_msgs/action/FollowJointTrajectory "$1"', json.dumps(goal), timeout=seconds+20)
    lines = {s.strip() for s in reply.splitlines()}
    if "Goal finished with status: SUCCEEDED" not in lines or "error_code: 0" not in lines:
        raise SystemExit("중단: 컨트롤러 도착 확인 실패\n" + reply)


def main(plan_only):
    recorded = degrees_by_name(json.loads(Path(__file__).with_name("grasp_start.json").read_text()))
    goal = recorded.copy()
    if goal[2] > J3_MAX:
        if goal[2] - J3_MAX > 2:
            raise SystemExit("중단: 기록된 joint3 목표가 모터 범위를 벗어났습니다.")
        goal[2] = J3_MAX
        print(f"joint3 기록 {recorded[2]:.2f}° → 모터 상한 {J3_MAX:.2f}° 적용")
    check_leader()
    start = current()
    stages = plan(start, goal)
    previous = start
    print("현재(도):", [round(x, 1) for x in start])
    for i, target in enumerate(stages, 1):
        check_segment(previous, target)
        print(f"구간 {i}/{len(stages)}:", [round(x, 1) for x in target], flush=True)
        previous = target
    if plan_only:
        print("PLAN OK (no motion)")
        return
    if input("이동 경로와 손목 케이블을 확인했으면 HOME 입력 > ").strip() != "HOME":
        raise SystemExit("취소")
    previous = start
    for target in stages:
        check_leader()
        measured = current()
        if distance(measured, previous) > TRACK_TOL:
            raise SystemExit("중단: 계획 후 팔 자세가 달라졌습니다. 다시 실행하세요.")
        check_segment(measured, target)
        send_segment(measured, target)
        actual = current()
        if distance(actual, target) > TRACK_TOL:
            raise SystemExit("중단: 관절 목표 도달 실패")
        previous = target
    print("복귀 후 실측 오차(도):", dict(zip(NAMES, [round(a-b, 1) for a,b in zip(actual, recorded)])))
    print("HOME OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan-only", action="store_true")
    main(parser.parse_args().plan_only)
