"""Configurable simulated LIMO fleet, known map, Nav2 and task overlays."""
import json
import os
import math
import re
from pathlib import Path
import yaml
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from disaster_city.work_course.gate import three_robot_course
from launch import LaunchDescription
from launch.actions import ExecuteProcess,TimerAction,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.utils import get_webots_home


def gate_tree(output):
    # Keep the installed planning and recovery behavior. Only the controller
    # selection differs for simulated gate waypoints.
    trees = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees'
    tree = ET.parse(trees / 'navigate_to_pose_w_replanning_and_recovery.xml')
    follow = tree.findall('.//FollowPath')
    if not follow:
        raise ValueError('Nav2 기본 트리에 FollowPath가 없습니다.')
    for node in follow:
        node.set('controller_id', 'GateFollowPath')
    tree.write(output, encoding='utf-8')


def generate_launch_description():
    root=Path(__file__).resolve().parent;repo=root.parent;out=root/'runtime'
    profile=Path(os.environ.get('CITY_SCENARIO_DIR',str(root/'profiles/junyong_10_damage'))).resolve()
    out.mkdir(parents=True,exist_ok=True)
    cfg=json.loads((profile/'scenario.json').read_text());port='1257'
    if three_robot_course(cfg):
        gate_tree(out/'sim3_gate.xml')
    source=(repo/'protos/LimoFourDiff.proto').read_text()
    while match:=re.search(r'\b(?:Camera|RangeFinder|Display)\s*\{',source):
        end,depth=match.end(),1
        while depth:depth+=(source[end]=='{')-(source[end]=='}');end+=1
        source=source[:match.start()]+source[end:]
    mr=os.environ.get('CITY_MR','0')=='1'
    if cfg.get('physical_robot_index') is not None and not mr:raise ValueError('MR profile requires CITY_MR=1')
    yolo=os.environ.get('CITY_YOLO','0')=='1'
    if yolo:
        source=source.replace('    children [','    children [\n      DEF DISASTER_RGB Camera { name "disaster_rgb" translation .15 0 .19 width 320 height 240 fieldOfView 1.25 }',1)
    source=source.replace('url "meshes/',f'url "{repo}/protos/meshes/')
    source=re.sub(r'\bLidar\s*\{','DEF EXPLORATION_LIDAR Lidar {\n translation 0 0 0.20',source)
    if cfg.get('course_search'):
        source=source.replace('DEF EXPLORATION_LIDAR Lidar {\n translation 0 0 0.20','DEF EXPLORATION_LIDAR Lidar {')
    proto=out/'LimoFourDiff.proto';proto.write_text(source)
    world=(profile/'city.wbt').read_text().replace('@CITY_ROOT@',str(root)).replace('WorldInfo {',f'EXTERNPROTO "{proto}"\nWorldInfo {{',1)
    physics_threads=max(1,min(int(os.environ.get('CITY_PHYSICS_THREADS','16')),os.cpu_count() or 1))
    # Keep CPU affinity unrestricted; Webots distributes independent physics islands.
    world=re.sub(r'\boptimalThreadCount\s+\d+', '', world)
    world=world.replace('WorldInfo {',f'WorldInfo {{\n  optimalThreadCount {physics_threads}',1)
    if profile==root:
        world+='\nTransform { translation -16 -9 0.015 children [ Shape { appearance PBRAppearance { baseColor 0.3 0.6 0.4 roughness 1 } geometry Box { size 1.2 1.2 0.02 } } ] }\n'
        world+='\nTransform { translation -14 -12.1 0.008 children [ Shape { appearance PBRAppearance { baseColor 0.24 0.35 0.45 roughness 1 } geometry Box { size 6 3 0.01 } } ] }\n'
    if mr:
        replica=(repo/'protos/LimoReplica.proto').read_text().replace('controller "<extern>"','controller "<none>"').replace('supervisor TRUE','supervisor FALSE').replace('url "meshes/',f'url "{repo}/protos/meshes/')
        (out/'LimoReplica.proto').write_text(replica)
        world=world.replace('WorldInfo {',f'EXTERNPROTO "{out}/LimoReplica.proto"\nWorldInfo {{',1)
        mr_cfg=None if cfg.get('course_search') else json.loads((profile/'mixed_reality.json').read_text())
    if mr and mr_cfg:
        x0,y0,x1,y1=mr_cfg['physical_bounds'];cx,cy=(x0+x1)/2,(y0+y1)/2
        for x,y,sx,sy in [(cx,y0,x1-x0,.04),(cx,y1,x1-x0,.04),(x0,cy,.04,y1-y0),(x1,cy,.04,y1-y0)]:
            world+=f'Transform {{ translation {x} {y} .03 children [ Shape {{ appearance PBRAppearance {{ baseColor .3 .7 .55 roughness 1 }} geometry Box {{ size {sx} {sy} .02 }} }} ] }}\n'
    for i,xy in enumerate(cfg['starts']):
        name=f'robot{i+1}'
        yaw=cfg.get('start_yaws',[math.pi/2]*len(cfg['starts']))[i]
        if mr and i==0:
            world+=f'DEF ROBOT1 LimoReplica {{ name "robot1" translation {xy[0]} {xy[1]} .145 rotation 0 0 1 {yaw} }}\n'
            continue
        world+=f'DEF {name.upper()} LimoFourDiff {{ name "{name}" translation {xy[0]} {xy[1]} 0.145 rotation 0 0 1 {yaw} controller "<extern>" }}\n'
        (out/f'{name}.urdf').write_text(f'''<robot name="{name}"><webots>
<device reference="laser"><ros><enabled>false</enabled></ros></device>
<device reference="imu compass"><ros><enabled>false</enabled></ros></device>
<plugin type="webots_ros2_limo.exploration_flat_driver.FlatDriver"><namespace>{name}</namespace></plugin>
</webots></robot>''')
    world+='Robot { name "city_observer" supervisor TRUE controller "<extern>" }\n'
    world_path = out / ('limo_work_search.wbt' if cfg.get('course_search') else 'city_six_limo.wbt')
    world_path.write_text(world)
    if yolo:
        (out/f'.{world_path.stem}.wbproj').write_text('Webots Project File version R2025a\n'+''.join(
            f'renderingDevicePerspectives: robot{i+1}:disaster_rgb;0;0.5;0;0\n' for i in range(len(cfg['starts']))))
    webots=WebotsLauncher(world=str(world_path),gui=True,mode=os.environ.get('CITY_WEBOTS_MODE','realtime'),port=port,ros2_supervisor=True)
    observer=ExecuteProcess(cmd=[str(Path(get_webots_home())/'webots-controller'),'--robot-name=city_observer','--port='+port,str(root/'supervisor.py')],output='screen')
    actions=[webots,webots._supervisor,observer,
        RegisterEventHandler(OnProcessExit(target_action=webots,on_exit=[EmitEvent(event=Shutdown(reason='City Webots closed'))])),
        RegisterEventHandler(OnProcessExit(target_action=observer,on_exit=[EmitEvent(event=Shutdown(reason='City supervisor ended'))])),
        Node(package='nav2_map_server',executable='map_server',name='city_map_server',parameters=[{'use_sim_time':True,'yaml_filename':str(profile/'city.yaml'),'topic_name':'course_prior' if cfg.get('course_search') else 'map','frame_id':'map'}]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='city_map_lifecycle',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['city_map_server']}])]
    if (profile/'room_aligned.yaml').exists():
        # Display only: virtual Nav2 continues using /map, not this real-room layer.
        actions.extend([
            Node(package='nav2_map_server',executable='map_server',name='real_room_reference_map',
                 parameters=[{'use_sim_time':True,'yaml_filename':str(profile/'room_aligned.yaml'),
                              'topic_name':'/disaster/real_room_map','frame_id':'map'}]),
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='real_room_reference_lifecycle',
                 parameters=[{'use_sim_time':True,'autostart':True,'node_names':['real_room_reference_map']}])])
    servers=[('controller_server','nav2_controller'),('smoother_server','nav2_smoother'),('planner_server','nav2_planner'),('behavior_server','nav2_behaviors'),('bt_navigator','nav2_bt_navigator')]
    for i in range(len(cfg["starts"])):
        if mr and i==0:continue
        name=f'robot{i+1}'
        actions.append(WebotsController(robot_name=name,namespace=name,port=port,parameters=[{'robot_description':str(out/f'{name}.urdf'),'use_sim_time':True,'set_robot_state_publisher':False}],output='screen'))
        actions.append(Node(package='tf2_ros',executable='static_transform_publisher',name=name+'_laser_mount',arguments=['--x','.103','--z','.111' if cfg.get('course_search') else '.366','--frame-id',name+'/base_link','--child-frame-id',name+'/laser_link']))
        params=yaml.safe_load((root/'config/nav2.yaml').read_text().replace('robot1',name))
        params.pop('amcl',None)
        c=params['controller_server']['ros__parameters']
        c['progress_checker_plugins']=[c.pop('progress_checker_plugin','progress_checker')]
        c['controller_frequency']=10.
        c['general_goal_checker'].update(xy_goal_tolerance=.22,yaw_goal_tolerance=3.14)
        c['progress_checker'].update(required_movement_radius=.1,movement_time_allowance=25.)
        c['FollowPath'].update(desired_linear_vel=cfg['speed_mps'],min_approach_linear_velocity=.08,rotate_to_heading_angular_vel=.8,max_angular_accel=10.,use_collision_detection=True)
        if cfg.get('merge_gate') and (not cfg.get('phase2_paired') or three_robot_course(cfg)):
            # Short gate legs otherwise spend most of their length slowing.
            # Keep obstacle scaling inside the 0.28 m inflation radius.
            c['FollowPath'].update(
                approach_velocity_scaling_dist=.30,
                cost_scaling_dist=.24,
                min_approach_linear_velocity=.09,
            )
        if three_robot_course(cfg):
            c['controller_plugins'].append('GateFollowPath')
            c['GateFollowPath'] = dict(c['FollowPath'],
                approach_velocity_scaling_dist=.16, min_approach_linear_velocity=.14,
                cost_scaling_dist=.18, regulated_linear_scaling_min_radius=.40,
                regulated_linear_scaling_min_speed=.10)
        if i == 0 and cfg.get('phase2_paired'):
            # Short approach segments dominate the wait for the simulated lead.
            c['FollowPath'].update(desired_linear_vel=.22, min_approach_linear_velocity=.10)
        params['planner_server']['ros__parameters']['expected_planner_frequency']=1.
        params['planner_server']['ros__parameters']['GridBased'].update(allow_unknown=False,tolerance=.15)
        params['bt_navigator']['ros__parameters']['bt_loop_duration']=50
        for cm in ('local_costmap','global_costmap'):
            p=params[cm][cm]['ros__parameters'];p['resolution']=.1;p['update_frequency']=3.
            p['inflation_layer']['inflation_radius']=.45
            p.pop('footprint',None);p['robot_radius']=.24;p['footprint_padding']=.01
        params['global_costmap']['global_costmap']['ros__parameters']['plugins']=['static_layer','inflation_layer']
        if cfg.get('prior_excludes_incidents') or cfg.get('course_search'):
            params['global_costmap']['global_costmap']['ros__parameters']['plugins']=['static_layer','obstacle_layer','inflation_layer']
            for cm in ('local_costmap','global_costmap'):
                params[cm][cm]['ros__parameters']['static_layer']['map_topic']='/disaster/observed_map'
        if cfg.get('course_search'):
            c['general_goal_checker']['xy_goal_tolerance']=.12
            for cm in ('local_costmap','global_costmap'):
                p=params[cm][cm]['ros__parameters']
                p['static_layer']['map_topic']=f'/{name}/course_navigation_map'
                p.update(resolution=.05,footprint='[[.16,.11],[.16,-.11],[-.16,-.11],[-.16,.11]]')
                p['inflation_layer']['inflation_radius']=.28
        if cfg.get('course_search') and os.environ.get('ROS_DISTRO')=='humble':
            c['progress_checker_plugin']=c.pop('progress_checker_plugins')[0]
            params['planner_server']['ros__parameters']['GridBased']['plugin']='nav2_navfn_planner/NavfnPlanner'
            behavior=params['behavior_server']['ros__parameters']
            for plugin in behavior['behavior_plugins']:
                behavior[plugin]['plugin']=behavior[plugin]['plugin'].replace('::','/')
        path=out/f'{name}_nav2.yaml';path.write_text(yaml.safe_dump({name:params}))
        nodes=[Node(package=p,executable=n,namespace=name,name=n,remappings=[('cmd_vel','cmd_vel_raw')],parameters=[str(path),{'use_sim_time':True}],output='screen') for n,p in servers]
        nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',namespace=name,name='navigation_lifecycle_manager',parameters=[{'use_sim_time':True,'autostart':True,'bond_timeout':15.,'node_names':[n for n,_ in servers]}]))
        actions.append(TimerAction(period=5.+5.*i,actions=nodes))
    actions.append(TimerAction(period=5.*len(cfg['starts'])+15.,actions=[ExecuteProcess(cmd=['python3','-m','webots_ros2_limo.exploration_startup','--ros-args','-p','include_slam:=false','-p','robots:=['+','.join(f'robot{i+1}' for i in range(len(cfg['starts'])) if not (mr and i==0))+']'],output='screen')]))
    if yolo:
        count = str(len(cfg['starts']))
        if cfg.get('course_search'):
            weights = [root/'models/work_course_yolo.pt']
            arguments = [str(weights[0]), count, '--course', '--first-robot', '1' if mr else '0']
        else:
            weights = [root/'models'/name for name in ('disaster_yolo.pt','disaster_facilities.pt','disaster_sinkhole.pt')]
            arguments = [str(weights[0]), count, str(weights[1]), str(weights[2])]
        for path in weights:
            if not path.is_file():raise FileNotFoundError(path)
        vision=ExecuteProcess(cmd=[os.environ.get('CITY_YOLO_PYTHON',str(Path.home()/'.venvs/human-yolo/bin/python')),
            '-m','disaster_city.yolo_node', *arguments],output='screen')
        actions.extend([vision,RegisterEventHandler(OnProcessExit(target_action=vision,on_exit=[EmitEvent(event=Shutdown(reason='City YOLO ended'))]))])
    actions.append(ExecuteProcess(cmd=['python3','-m','disaster_city.peer_guard','--ros-args','-p',f"robots:={len(cfg['starts'])}"],output='screen'))
    runtime=ExecuteProcess(cmd=[os.environ.get('CITY_RUNTIME_PYTHON','python3'),'-m','disaster_city.mission_node','--ros-args','-p','use_sim_time:=true'],output='screen')
    if yolo:
        actions.append(ExecuteProcess(cmd=['python3','-m','disaster_city.camera_viewer', str(len(cfg['starts'])), '1' if mr else '0'],output='screen'))
    if os.environ.get('CITY_BT_WINDOW','1')=='1':
        actions.append(ExecuteProcess(cmd=['python3','-m','disaster_city.bt_viewer'],output='screen'))
    if os.environ.get('CITY_TASK_WINDOW','0')=='1':
        actions.append(ExecuteProcess(cmd=['python3','-m','disaster_city.hud'],output='screen'))
    actions.extend([runtime,
        RegisterEventHandler(OnProcessExit(target_action=runtime,on_exit=[EmitEvent(event=Shutdown(reason='City mission process ended'))]))])
    rviz={'Panels':[{'Class':'rviz_common/Displays','Name':'Displays'},{'Class':'rviz_common/Views','Name':'Views'}], 'Visualization Manager':{'Class':'','Global Options':{'Fixed Frame':'map','Background Color':'48; 48; 48','Frame Rate':8},
        'Displays':[{'Class':'rviz_default_plugins/Map','Name':'Known city map','Enabled':True,'Topic':{'Value':'/disaster/observed_map' if cfg.get('prior_excludes_incidents') or cfg.get('course_search') else '/map','Durability Policy':'Transient Local'},'Color Scheme':'map','Alpha':1.,'Draw Behind':True},
                    {'Class':'rviz_default_plugins/MarkerArray','Name':'Robots and discovered tasks','Enabled':True,'Topic':{'Value':'/disaster/markers','Durability Policy':'Transient Local'}}],
        'Tools':[{'Class':'rviz_default_plugins/Interact'},{'Class':'rviz_default_plugins/MoveCamera'}, {'Class':'rviz_default_plugins/Select'}],
        'Views':{'Current':{'Class':'rviz_default_plugins/TopDownOrtho','Name':'City','Target Frame':'map','Scale':18.,'X':0.,'Y':0.,'Angle':0.}}}}
    if (profile/'room_aligned.yaml').exists():
        rviz['Visualization Manager']['Displays'].append({
            'Class':'rviz_default_plugins/Map','Name':'Real robot room reference (virtual robots may cross boundary)',
            'Enabled':True,'Topic':{'Value':'/disaster/real_room_map','Durability Policy':'Transient Local'},
            'Color Scheme':'map','Alpha':.55,'Draw Behind':False})
    for i in range(len(cfg['starts'])):
        rviz['Visualization Manager']['Displays'].append({'Class':'rviz_default_plugins/Path','Name':f'robot{i+1} path','Enabled':True,'Topic':{'Value':f'/robot{i+1}/course_path' if three_robot_course(cfg) else f'/robot{i+1}/plan','Durability Policy':'Volatile'},'Color':'80; 140; 190','Line Width':.04,'Alpha':.65})
    rviz['Window Geometry']={'Width':1100,'Height':900}
    rviz['Visualization Manager']['Displays'].insert(0,{'Class':'rviz_default_plugins/Grid','Name':'1m grid','Enabled':True,'Cell Size':1.,'Plane Cell Count':40,'Alpha':.15,'Color':'110; 110; 110'})
    (out/'city.rviz').write_text(yaml.safe_dump(rviz))
    actions.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(out/'city.rviz')],parameters=[{'use_sim_time':True}],additional_env={'LIBGL_ALWAYS_SOFTWARE':'1'}))
    return LaunchDescription(actions)
