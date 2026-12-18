"""Plan a model-checked return to the FIRE ACT start pose from joint feedback."""
import argparse
import subprocess
import sys
from pathlib import Path

POSE_RUNNER = Path.home() / 'door_bt/scenarios/limo_room_demo/door_bt/arm_pose.py'
PLANNER = '/workspace/omx_fire_home/fire_return_v1'


def query_planner(current, goal, *, line_only=False, release_only=False):
    executable = "/workspace/omx_fire_home/fire_release_v1" if release_only else PLANNER
    launch = (
        'desc=$(ros2 pkg prefix --share open_manipulator_description) && '
        'cfg=$(ros2 pkg prefix --share open_manipulator_moveit_config) && '
        'exec "$1" "$desc/urdf/omx_f/omx_f.urdf" "$cfg/config/omx_f/omx_f.srdf" "${@:2}"'
    )
    args = [str(value) for value in (*current, *goal)]
    if line_only:
        args.append('--check-line')
    result = subprocess.run(
        ['docker', 'exec', 'open_manipulator', 'bash', '-ic', launch, 'planner', executable, *args],
        stdout=subprocess.PIPE, text=True, timeout=45,
    )
    if result.returncode:
        raise SystemExit("No verified arm path for this segment; no trajectory sent for it.")
    return result.stdout.splitlines()


def main(plan_only=False):
    # Use the same checked single-goal runner as the door and doll poses.
    cmd = [sys.executable, '-u', str(POSE_RUNNER), 'fire']
    if plan_only:
        subprocess.run([*cmd, '--plan-only'], stdin=subprocess.DEVNULL, check=True)
        return
    ready = done = False
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, bufsize=1) as child:
        try:
            for line in child.stdout:
                print(line, end='', flush=True)
                if line.strip() == 'POSE_READY' and not ready:
                    child.stdin.write('GO\n')
                    child.stdin.flush()
                    ready = True
                elif line.strip() == 'POSE_DONE':
                    done = True
        finally:
            # EOF signals cancellation to the BT client's tracking loop.
            child.stdin.close()
        if child.wait() or not (ready and done):
            raise SystemExit('FIRE START failed')
    print('HOME OK', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan-only', action='store_true', help='Read encoders and plan without sending any trajectory')
    main(plan_only=parser.parse_args().plan_only)
