"""Use the installed WEGO stack for physical robot1 in the mixed course."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET
from tempfile import NamedTemporaryFile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(share, launch_file, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / launch_file)),
        launch_arguments=arguments.items())


def configure_paired_navigation(params, default_tree, output):
    controller = params['controller_server']['ros__parameters']
    radius = .12
    for name in controller.get('controller_plugins', ['FollowPath']):
        plugin = controller.get(name, {})
        if plugin.get('plugin') == 'dwb_core::DWBLocalPlanner':
            # RotateToGoal can forbid translation inside its own XY window.
            old = plugin.get('xy_goal_tolerance', 'default')
            plugin['xy_goal_tolerance'] = radius
            print(f'paired DWB {name} xy_goal_tolerance {old} -> {radius}', flush=True)

    checkers = controller.setdefault('goal_checker_plugins', ['general_goal_checker'])
    for name in checkers:
        controller[name]['xy_goal_tolerance'] = radius
    regular = checkers[0]
    controller['paired_door_checker'] = dict(
        plugin='nav2_controller::SimpleGoalChecker', xy_goal_tolerance=radius,
        yaw_goal_tolerance=math.radians(35), stateful=False)
    checkers.append('paired_door_checker')

    # With multiple checkers, Humble needs an explicit id for each FollowPath.
    # Retain the installed planner, recovery subtree and normal goal checker.
    navigator = params['bt_navigator']['ros__parameters']
    tree = ET.parse(navigator.get('default_nav_to_pose_bt_xml') or default_tree)
    paths = tree.findall('.//FollowPath')
    if not paths:
        raise ValueError('Nav2 기본 트리에 FollowPath가 없습니다.')
    for path in paths:
        if not path.get('goal_checker_id'):
            path.set('goal_checker_id', regular)
    normal = output / 'paired_normal.xml'
    tree.write(normal, encoding='utf-8')
    navigator['default_nav_to_pose_bt_xml'] = str(normal)
    for path in paths:
        path.set('goal_checker_id', 'paired_door_checker')
    tree.write(output / 'paired_door.xml', encoding='utf-8')


def bringup(context):
    wego = Path(get_package_share_directory('wego_2d_nav'))
    description = Path(get_package_share_directory('limo_description'))
    ekf = Path(get_package_share_directory('robot_localization'))
    drive = LaunchConfiguration('drive').perform(context) == 'true'
    paired = LaunchConfiguration('paired').perform(context) == 'true'
    room_map = (Path(__file__).resolve().parents[1]/'disaster_city/runtime/paired_room/gate.yaml'
                if paired else wego/'maps/map.yaml')
    if not room_map.is_file():
        raise FileNotFoundError(room_map)
    command_topic = '/cmd_vel' if drive else '/work_course/preparation/unused_cmd_vel'
    stock_params = str(wego / 'params' / 'diff_navigation_params.yaml')
    with open(stock_params) as source:
        navigation_params = yaml.safe_load(source)
    costmap = navigation_params['global_costmap']['global_costmap']['ros__parameters']
    costmap['static_layer']['map_topic'] = '/map' if paired else '/robot1/course_navigation_map'
    if paired:
        trees = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees'
        configure_paired_navigation(navigation_params,
                                    trees / 'navigate_to_pose_w_replanning_and_recovery.xml',
                                    Path(__file__).resolve().parent)
    with NamedTemporaryFile(prefix='work-course-nav2-', suffix='.yaml', mode='w',
                            delete=False) as generated:
        yaml.safe_dump(navigation_params, generated)
        params_file = generated.name
    sensors = [include(Path(get_package_share_directory('ydlidar_ros2_driver')),
                       'ydlidar.launch.py')] if paired else []
    return sensors + [
        Node(package='limo_base', executable='limo_base', namespace='limo',
             parameters=[{'port_name': 'ttylimo', 'pub_odom_tf': False}],
             remappings=[('/cmd_vel', command_topic)], output='screen'),
        include(description, 'load_urdf.launch.py'),
        include(ekf, 'limo_ekf_launch.py'),
        Node(package='nav2_map_server', executable='map_server', name='work_course_real_map',
             parameters=[{'yaml_filename': str(room_map)}], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=[stock_params, {'use_sim_time': False, 'set_initial_pose': False}],
             output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='work_course_real_localization',
             parameters=[{'autostart': True, 'node_names': ['work_course_real_map', 'amcl']}]),
        Node(package='rclcpp_components', executable='component_container_isolated',
             name='nav2_container', parameters=[{'autostart': True}], output='screen'),
        include(wego, 'navigation_only_launch.py', params_file=params_file),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('paired', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('drive', default_value='false', choices=['false', 'true'],
                              description='Connect Nav2 velocity output to the real chassis'),
        OpaqueFunction(function=bringup),
    ])
