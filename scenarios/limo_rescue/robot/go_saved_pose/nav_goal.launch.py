"""Standard Nav2 navigation plus a map server; use the existing map TF."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    here = Path(__file__).resolve().parent
    map_enabled = IfCondition(LaunchConfiguration('start_map_server'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file',default_value=str(here/'nav2_params.yaml')),
        DeclareLaunchArgument('start_map_server', default_value='true'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', condition=map_enabled, parameters=[{
                 'yaml_filename': str(Path.home() / 'maps/stops_1213/map.yaml'),
                 'use_sim_time': False, 'frame_id': 'map', 'topic_name': 'map',
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_saved_map', output='screen',
             condition=map_enabled, parameters=[{
                 'use_sim_time': False, 'autostart': True, 'node_names': ['map_server'],
             }]),
        DeclareLaunchArgument('isolate_velocity', default_value='false'),
        SetRemap(src='cmd_vel', dst='/saved_pose_nav/input',
                 condition=IfCondition(LaunchConfiguration('isolate_velocity'))),
        SetRemap(src='cmd_vel_smoothed', dst='/saved_pose_nav/velocity',
                 condition=IfCondition(LaunchConfiguration('isolate_velocity'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('nav2_bringup')) / 'launch/navigation_launch.py')),
            launch_arguments={
                'namespace': '', 'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'false', 'use_composition': 'False', 'autostart': 'true',
            }.items()),
    ])
