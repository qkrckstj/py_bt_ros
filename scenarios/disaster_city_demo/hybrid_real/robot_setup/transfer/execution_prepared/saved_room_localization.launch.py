"""Localize against the saved measured room; this launch never drives the base."""
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    folder=Path(__file__).resolve().parent
    settings=yaml.safe_load((folder/'saved_room_localization.yaml').read_text())
    return LaunchDescription([
        Node(package='nav2_map_server',executable='map_server',name='saved_room_map_server',
             parameters=[{'yaml_filename':settings['map_yaml'],'use_sim_time':False,'topic_name':'map','frame_id':'map'}]),
        Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[settings['amcl']]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='room_localization_lifecycle',
             parameters=[{'use_sim_time':False,'autostart':True,'node_names':['saved_room_map_server','amcl']}])])
