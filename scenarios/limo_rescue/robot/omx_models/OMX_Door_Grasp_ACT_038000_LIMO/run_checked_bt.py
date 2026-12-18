import base64
import io
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import torch
import websocket
from PIL import Image
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

home = Path.home()
model = Path(__file__).resolve().parent / "pretrained_model"
names = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]
state = "/omx_act/joint_positions"
camera = "/camera1/image_raw/compressed"
command = "/leader/joint_trajectory"
image_key = "observation.images.rgb.camera1"
url = "ws://127.0.0.1:7090"
frame_seconds = 1.0 / 30.0
# Speed used to time adjacent trajectory points, including the gripper.
max_joint_speed = math.radians(24.0)
# ID 12 through 15 run in position mode. Keep one encoder tick inside
# the configured limits to allow for the driver's radians-to-ticks conversion.
tick = 2 * math.pi / 4096
motor_lo = np.array([-np.inf, 831 - 2048, 1025 - 2048, 1 - 2048, 1 - 2048, -np.inf]) * tick
motor_hi = np.array([np.inf, 3128 - 2048, 3139 - 2048, 4094 - 2048, 4094 - 2048, np.inf]) * tick

def trajectory_points(start, targets, lower, upper):
    points = []
    elapsed_ns = 0
    previous = start
    for target in targets:
        position = np.clip(target, lower, upper)
        distance = float(np.max(np.abs(position - previous)))
        seconds = max(frame_seconds, distance / max_joint_speed)
        elapsed_ns += math.ceil(seconds * 1_000_000_000)
        sec, nanosec = divmod(elapsed_ns, 1_000_000_000)
        points.append({"positions": position.tolist(),
                       "time_from_start": {"sec": sec, "nanosec": nanosec}})
        previous = position
    return points, elapsed_ns / 1_000_000_000

def send(ws, **message):
    ws.send(json.dumps(message))

def observe(after=0.0):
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
                if min(ts, tc) > after and abs(ts - tc) < 0.25 and -0.1 <= time.time() - min(ts, tc) < 0.6:
                    break
        else:
            raise SystemExit("Fresh camera and joint feedback unavailable.")
    finally:
        ws.close()

    by_name = dict(zip(joints["name"], joints["position"]))
    q = np.array([by_name[n] for n in names], dtype=float)
    img = Image.open(io.BytesIO(base64.b64decode(picture["data"]))).convert("RGB")
    if img.size != (width, height) or not np.isfinite(q).all():
        raise SystemExit("Observation does not match model inputs.")
    rgb = torch.from_numpy(np.array(img)).permute(2, 0, 1).float() / 255
    return q, rgb, min(ts, tc)

def predict_plan(q, rgb):
    obs = {"observation.state": torch.tensor(q, dtype=torch.float32)[None],
           image_key: rgb[None]}
    with torch.inference_mode():
        chunk = policy.predict_action_chunk(pre(obs))[0]
        actions = post(chunk).detach().cpu().numpy()
    if actions.shape != (policy.config.chunk_size, len(names)) or not np.isfinite(actions).all():
        raise SystemExit("Invalid model output")

    return actions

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

from lerobot.configs.policies import PreTrainedConfig
config = PreTrainedConfig.from_pretrained(str(model))
config.device = "cpu"
policy = ACTPolicy.from_pretrained(str(model), config=config).to("cuda").eval()
config.device = "cuda"
pre, post = make_pre_post_processors(policy.config, pretrained_path=str(model), preprocessor_overrides={"device_processor": {"device": "cuda"}})
_, height, width = policy.config.input_features[image_key].shape
from safetensors.numpy import load_file
stats_file, = model.glob("*unnormalizer_processor.safetensors")
stats = load_file(str(stats_file))
lo, hi = [np.asarray(stats[f"action.{k}"]).reshape(-1) for k in ("min", "max")]
if lo.shape != (6,) or hi.shape != (6,) or not np.isfinite([lo, hi]).all() or np.any(lo > hi):
    raise SystemExit("Invalid checkpoint action limits.")
lo = np.maximum(lo, motor_lo)
hi = np.minimum(hi, motor_hi)
if np.any(lo > hi):
    raise SystemExit("Checkpoint and motor limits do not overlap.")

info = subprocess.check_output([
    "docker", "exec", "open_manipulator", "bash", "-ic",
    "ros2 topic info /leader/joint_trajectory -v"
], text=True, timeout=10).splitlines()
if "Publisher count: 0" not in info or "Node name: arm_controller" not in info:
    raise SystemExit("Expected the arm follower with no competing publisher.")

if sys.argv[1:] == ["--check-input"]:
    q, rgb, _ = observe()
    print(f"LIVE_INPUT_OK joints={len(q)} image={tuple(rgb.shape)}", flush=True)
    raise SystemExit(0)

# Exercise the CUDA kernels before sampling the first live pose.
predict_plan(np.zeros(6), torch.zeros(3, height, width))
client = (home / "omx_models/FT79_031000/ft69_timed_action.py").read_text()
helper = subprocess.Popen(
    ["docker", "exec", "-i", "open_manipulator", "bash", "-ic",
     'exec python3 -u -c "$1"', "door_grasp_action", client],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
trial = Path("/tmp") / time.strftime("door38_grasp_%Y%m%d_%H%M%S")
trial.mkdir()
print("trial", trial, flush=True)
from door_guard import DoorGuard, record
guard = DoorGuard()
after = 0.0
previous = None
base_offset = None
active = False
start_pose = np.array(json.loads((model.parent / "start_pose.json").read_text())["degrees"])
deadline = time.monotonic() + 180
try:
    if helper.stdout.readline().strip() != "READY":
        raise RuntimeError("Action server unavailable")
    for i in range(120):
        after_limit = after
        q, rgb, stamp = observe(after_limit)
        after = stamp
        if base_offset is None:
            base_offset = 2 * math.pi * round((q[0]-math.radians(start_pose[0]))/(2*math.pi))
        # Use the demonstration's encoder turn for inference. Restore the live turn for commands.
        q[0] -= base_offset
        measured = np.degrees(q)
        print("measured", i, measured.round(1), flush=True)
        Image.fromarray((rgb.permute(1, 2, 0).numpy()*255).round().astype("uint8")).save(trial / f"{i:03}.jpg")
        if previous is None and np.max(np.abs(measured-start_pose)) > 5:
            raise SystemExit("Run go_door_start.py before this trial")
        if previous is not None:
            if np.max(np.abs(np.degrees(q[:5]-previous[:5]))) > 8:
                raise SystemExit("Tracking error exceeds 8 degrees")
        targets = np.clip(predict_plan(q, rgb), lo, hi)
        record(trial, i, q, observed_at=stamp, after=after_limit, predicted_deg=np.degrees(targets).tolist())
        if np.max(np.abs(np.degrees(targets[0,:5]-q[:5]))) > 25:
            raise SystemExit("Unexpected first arm target")
        try:
            targets = guard.filter(q, targets)
        except RuntimeError as exc:
            record(trial, i, q, stopped=str(exc))
            raise SystemExit(str(exc))
        record(trial, i, q, sent_deg=np.degrees(targets).tolist(), close=guard.closed, reason=guard.reason)
        if not len(targets):
            print(f"Holding position: {guard.reason}", flush=True)
            time.sleep(0.12)
            continue
        if guard.closed:
            print("Door: hold arm and close once", flush=True)
        start = q.copy()
        if previous is not None:
            use_previous = np.abs(previous-targets[0]) > np.abs(q-targets[0])
            start[use_previous] = previous[use_previous]
        points, duration = trajectory_points(start, targets, lo, hi)
        for point in points:
            point['positions'][0] += base_offset
        if time.monotonic()+duration > deadline:
            raise SystemExit("Trial time limit reached")
        if not -0.1 <= time.time() - stamp < 1.0:
            raise SystemExit("Observation is stale")
        print("chunk", i, "points", len(points), "last", np.degrees(targets[-1]).round(1),
              "seconds", round(duration, 2), flush=True)
        active = True
        helper.stdin.write(json.dumps(dict(names=names, points=points))+"\n")
        helper.stdin.flush()
        result = next(json.loads(line) for line in helper.stdout if line.startswith("{") and '"status"' in line)
        active = False
        print("controller", result, flush=True)
        if result["status"] != 4 or result["code"] != 0:
            raise SystemExit("Controller stopped trajectory")
        previous = targets[-1]
        after = time.time()
        if guard.closed:
            actual, _, observed = observe(after)
            actual[0] -= base_offset
            record(trial, i, actual, final=True)
            if np.max(np.abs(np.degrees(actual[:5]-previous[:5]))) > 8:
                raise SystemExit('Door arm tracking error at closure')
            guard.check_close(actual)
            print('Close command completed, measured gripper degrees:', round(np.degrees(actual[-1]),1), flush=True)
            break
    else:
        raise SystemExit('Door approach exhausted without closing')
finally:
    if active:
        subprocess.run(["docker","exec","open_manipulator","bash","-ic",
                        "timeout 6 ros2 service call /arm_controller/follow_joint_trajectory/_action/cancel_goal action_msgs/srv/CancelGoal '{}'"])
    helper.stdin.close()
    helper.wait(timeout=8)
