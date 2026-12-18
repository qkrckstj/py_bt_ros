from pathlib import Path
from xml.etree import ElementTree
import fcntl
import math
import os
import subprocess
import sys
import time
import yaml

BASE = Path(__file__).resolve().parent
MODELS = Path.home() / 'omx_models'
DOOR = MODELS / 'OMX_Door_Grasp_ACT_038000_LIMO'
FIRE = MODELS / 'OMX_Fire_ACT_090000_LIMO'
PYTHON = '/usr/bin/python3'
COMMANDS = {
    'Release': [PYTHON, DOOR / 'doorfire_release.py'],
    'Retract': [PYTHON, DOOR / 'doorfire_retract.py'],
    'AlignDoor': [PYTHON, BASE / 'door_retry.py'],
    'VerifyDoor': [PYTHON, BASE / 'precision_ros.py'],
    'DoorHome': [PYTHON, DOOR / 'door_clean_home.py'],
    'DoorGrasp': ['bash', DOOR / 'run_checked.sh'],
    'FireHome': [PYTHON, FIRE / 'go_fire_start.py'],
    'FireACT': ['bash', FIRE / 'run.sh'],
}

def at_start():
    import rclpy
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init()
    node = rclpy.create_node('doorfire_start_check')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pose = waypoints['start']
    try:
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                tf = buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            except TransformException:
                continue
            age = (node.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if not 0 <= age < 0.5:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            return (math.hypot(t.x-pose['x_m'], t.y-pose['y_m']) <= 0.04
                    and abs(math.remainder(yaw-pose['yaw_rad'], 2*math.pi)) <= math.radians(3))
        return False
    finally:
        node.destroy_node()
        rclpy.shutdown()

def navigate(target):
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    import rclpy
    rclpy.init()
    node = rclpy.create_node('doorfire_navigation')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    try:
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError('Nav2 navigate_to_pose unavailable')
        waypoint = waypoints[target]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(waypoint['x_m'])
        goal.pose.pose.position.y = float(waypoint['y_m'])
        for key, value in waypoint['orientation'].items():
            setattr(goal.pose.pose.orientation, key, float(value))
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=6)
        if not sent.done():
            raise RuntimeError('Nav2 goal acknowledgement timed out')
        handle = sent.result()
        if not handle.accepted:
            return False
        result = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(node, result, timeout_sec=90)
        finally:
            if not result.done():
                canceled = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, canceled, timeout_sec=5)
                raise RuntimeError('Navigation interrupted, cancellation requested')
        return result.result().status == 4
    finally:
        node.destroy_node()
        rclpy.shutdown()

def run(node):
    print(node.tag, node.attrib, flush=True)
    if node.tag == 'Sequence':
        return all(run(child) for child in node)
    if node.tag == 'RetryUntilSuccessful':
        return any(run(node[0]) for _ in range(int(node.attrib['num_attempts'])))
    if node.tag == 'Navigate':
        return navigate(node.attrib['target'])
    if node.tag == 'AtStart':
        return at_start()
    return subprocess.run(COMMANDS[node.tag], cwd=BASE).returncode == 0

if __name__ == '__main__':
    lock = (BASE / '.doorfire.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    tree = ElementTree.parse(BASE / 'default_bt.xml').getroot()
    main = tree.find(f"BehaviorTree[@ID='{tree.attrib['main_tree_to_execute']}']")
    waypoints = yaml.safe_load((BASE.parent / 'waypoints.yaml').read_text())['waypoints']
    problems = []
    for node in main.iter():
        if node.tag == 'Navigate' and node.get('target') not in waypoints:
            problems.append('Missing base waypoint: ' + str(node.get('target')))
        if node.tag not in {*COMMANDS, 'Navigate', 'AtStart', 'BehaviorTree', 'Sequence', 'RetryUntilSuccessful'}:
            problems.append('Missing action: ' + node.tag)
    for command in COMMANDS.values():
        if not command[-1].is_file():
            problems.append('Missing file: ' + str(command[-1]))
    if problems:
        sys.exit('\n'.join(dict.fromkeys(problems)))
    sys.exit(0 if run(main[0]) else 1)
