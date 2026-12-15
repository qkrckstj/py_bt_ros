"""Use the installed WEGO stack for physical robot1 in the mixed course."""

from pathlib import Path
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


def bringup(context):
    wego = Path(get_package_share_directory('wego_2d_nav'))
    description = Path(get_package_share_directory('limo_description'))
    ekf = Path(get_package_share_directory('robot_localization'))
    drive = LaunchConfiguration('drive').perform(context) == 'true'
    command_topic = '/cmd_vel' if drive else '/work_course/preparation/unused_cmd_vel'
    stock_params = str(wego / 'params' / 'diff_navigation_params.yaml')
    with open(stock_params) as source:
        navigation_params = yaml.safe_load(source)
    costmap = navigation_params['global_costmap']['global_costmap']['ros__parameters']
    costmap['static_layer']['map_topic'] = '/robot1/course_navigation_map'
    with NamedTemporaryFile(prefix='work-course-nav2-', suffix='.yaml', mode='w',
                            delete=False) as generated:
        yaml.safe_dump(navigation_params, generated)
        params_file = generated.name
    return [
        Node(package='limo_base', executable='limo_base', namespace='limo',
             parameters=[{'port_name': 'ttylimo', 'pub_odom_tf': False}],
             remappings=[('/cmd_vel', command_topic)], output='screen'),
        include(description, 'load_urdf.launch.py'),
        include(ekf, 'limo_ekf_launch.py'),
        Node(package='nav2_map_server', executable='map_server', name='work_course_real_map',
             parameters=[{'yaml_filename': str(wego / 'maps' / 'map.yaml')}], output='screen'),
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
        DeclareLaunchArgument('drive', default_value='false', choices=['false', 'true'],
                              description='Connect Nav2 velocity output to the real chassis'),
        OpaqueFunction(function=bringup),
    ])
