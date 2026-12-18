import base64
import io
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from place_geometry import Placement, tip
import websocket
from PIL import Image
if sys.argv[1:] != ["--live"] or not sys.stdin.isatty():
    raise SystemExit("Use bash run_hybrid.sh --live in an interactive terminal")
from fire_hybrid import FireHybrid
from fire_timing import trajectory_points, TURN_SPEED_DEG, GRIP_SPEED_DEG
from grip_guard import check_arm, plan_checked, log_sample
from fire_checker import Checker
hybrid = FireHybrid()
home = Path.home()
root = Path(__file__).resolve().parent
names = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]
state = "/omx_act/joint_positions"
camera = "/camera1/image_raw/compressed"
command = "/leader/joint_trajectory"

url = "ws://127.0.0.1:7090"
# ID 12 through 15 run in position mode. Keep one encoder tick inside
# the configured limits to allow for the driver's radians-to-ticks conversion.
tick = 2 * math.pi / 4096
motor_lo = np.array([-np.inf, 831 - 2048, 1025 - 2048, 1 - 2048, 1 - 2048, -np.inf]) * tick
motor_hi = np.array([np.inf, 3128 - 2048, 3139 - 2048, 4094 - 2048, 4094 - 2048, np.inf]) * tick

def send(ws, **message):
    ws.send(json.dumps(message))

def observe():
    ws = websocket.create_connection(url, timeout=3)
    try:
        for topic in (state, camera):
            send(ws, op="subscribe", topic=topic, queue_length=1, throttle_rate=150 if topic == camera else 0)
        frames = {}
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            event = json.loads(ws.recv())
            if event.get("op") != "publish" or event.get("topic") not in (state, camera):
                continue
            msg = event["msg"]
            stamp = msg["header"]["stamp"]
            frames[event["topic"]] = (stamp["sec"] + stamp["nanosec"] / 1e9, msg)
            if len(frames) == 2:
                ts, joints = frames[state]
                tc, picture = frames[camera]
                if abs(ts - tc) < 0.25 and -0.1 <= time.time() - min(ts, tc) < 0.6:
                    break
        else:
            raise SystemExit("Fresh camera and joint feedback unavailable.")
    finally:
        ws.close()

    by_name = dict(zip(joints["name"], joints["position"]))
    q = np.array([by_name[n] for n in names], dtype=float)
    img = Image.open(io.BytesIO(base64.b64decode(picture["data"]))).convert("RGB")
    if len(q)!=6 or not np.isfinite(q).all():
        raise SystemExit("Invalid joint feedback")
    return q, img, min(ts, tc)

controller_states = subprocess.check_output(
    ["docker", "exec", "open_manipulator", "bash", "-ic",
     "ros2 control list_controllers"],
    text=True, timeout=10, stderr=subprocess.DEVNULL,
)
if not any(
    len(fields) >= 3 and fields[0] == "arm_controller" and fields[-1] == "active"
    for fields in (line.split() for line in controller_states.splitlines())
):
    raise SystemExit("arm_controller is inactive. No trajectory was sent.")

# Preserve the original action bounds without loading the ACT checkpoint.
lo = np.maximum(motor_lo, [-.0276116543,-2.07087398,-1.15662146,-1.22871864,-.21935925,-.02454369])
hi = np.minimum(motor_hi, [3.29959273,1.18730116,1.73033035,1.02009726,.22702916,.70563113])

info = subprocess.check_output([
    "docker", "exec", "open_manipulator", "bash", "-ic",
    "ros2 topic info /leader/joint_trajectory -v"
], text=True, timeout=10).splitlines()
if "Publisher count: 0" not in info or "Node name: arm_controller" not in info:
    raise SystemExit("Expected the arm follower with no competing publisher.")

client = (root / "fire_timed_action.py").read_text()
helper = subprocess.Popen(
    ["docker", "exec", "-i", "open_manipulator", "bash", "-ic",
     'exec python3 -u -c "$1"', "fire_action", client],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
trial = Path("/tmp") / time.strftime("fire90_hybrid_%Y%m%d_%H%M%S")
trial.mkdir()
print("trial", trial, flush=True)
print(f"회전 상한 {TURN_SPEED_DEG:g}°/s, 그리퍼 {GRIP_SPEED_DEG:g}°/s", flush=True)
previous = None
grasp = placement = None
active = False
start_pose = np.array(json.loads((root / "start_pose.json").read_text())["degrees"])
deadline = time.monotonic() + 180
query_planner = None
try:
    query_planner = Checker()
    if helper.stdout.readline().strip() != "READY":
        raise RuntimeError("Action server unavailable")
    for i, phase in enumerate((*hybrid.phases[:-1], *Placement.phases, "finish")):
        q, rgb, stamp = observe()
        log_sample(trial,phase,"arrival",q,stamp,previous)
        hybrid.check_arrival(q, previous)
        measured = np.degrees(q)
        print("measured", i, measured.round(1), flush=True)
        rgb.save(trial / f"{i:03}.jpg")
        if previous is None and np.max(np.abs(measured-start_pose)) > 5:
            raise SystemExit("Run go_fire_start.py before this trial")
        if previous is not None:
            check_arm(previous,q,8,"추종 오차")
        print("phase", phase, flush=True)
        if phase == "finish":
            if measured[5] < 34:
                raise SystemExit("Gripper did not open")
            print("그리퍼 열림 확인. 통 위치는 직접 확인하세요.")
            break
        if phase == "lift":
            grasp = q.copy()
        if phase == "place":
            placement = Placement(grasp, q)
            print("목표 전방 %.1f mm, 높이 %.1f mm" % (placement.x*1000,placement.z*1000))
        def plan_at(sample, *, confirmed=False):
            if placement is None:
                return hybrid.plan(sample,lo,hi,query_planner,confirmed=confirmed)
            return placement.plan(phase,sample,lo,hi,query_planner)
        if phase in ("lift", "turn") or placement is not None:
            targets,q,stamp = plan_checked(phase,q,observe,plan_at,trial,previous=previous)
        else:
            targets = plan_at(q)
        if phase == "open":
            placement.check_release(q)
        with (trial / "rotation.jsonl").open("a") as log:
            print(json.dumps(dict(chunk=i, phase=phase, measured_deg=np.degrees(q).tolist(),
                                  selected_deg=np.degrees(targets).tolist())), file=log)
        if np.max(np.abs(np.degrees(targets[0,:5]-q[:5]))) > 25:
            raise SystemExit("Unexpected first arm target")
        start = q.copy()
        if previous is not None:
            use_previous = np.abs(previous-targets[0]) > np.abs(q-targets[0])
            start[use_previous] = previous[use_previous]
        # A constant closed command is already active while holding the cup.
        if phase in ("lift","turn","place") and previous[5] == targets[0,5]:
            start[5] = previous[5]
        points, duration = trajectory_points(start, targets, lo, hi, phase=phase)
        if time.monotonic()+duration > deadline:
            raise SystemExit("Trial time limit reached")
        if not -0.1 <= time.time() - stamp < 1.0:
            raise SystemExit("Observation is stale")
        print("chunk", i, "points", len(points), "last", np.degrees(targets[-1]).round(1),
              "seconds", round(duration, 2), flush=True)
        active = True
        helper.stdin.write(json.dumps(dict(names=names, points=points, phase=phase))+"\n")
        helper.stdin.flush()
        result = next(json.loads(line) for line in helper.stdout if line.startswith("{") and '"status"' in line)
        active = False
        print("controller", result, flush=True)
        if result["status"] != 4 or result["code"] != 0:
            raise SystemExit("Controller stopped trajectory")
        previous = targets[-1]
        if placement is None:
            hybrid.completed()
        else:
            hybrid.handoff = False
except (SystemExit, Exception) as exc:
    with (trial/'feedback.jsonl').open('a') as log:
        print(json.dumps(dict(time=time.time(),phase=locals().get("phase","init"),
                              event="stop",error=str(exc)),ensure_ascii=False),file=log)
    raise
finally:
    if active:
        subprocess.run(["docker","exec","open_manipulator","bash","-ic",
                        "timeout 6 ros2 service call /arm_controller/follow_joint_trajectory/_action/cancel_goal action_msgs/srv/CancelGoal '{}'"])
    helper.stdin.close()
    try:
        helper.wait(timeout=8)
    finally:
        if query_planner is not None:
            query_planner.close()
