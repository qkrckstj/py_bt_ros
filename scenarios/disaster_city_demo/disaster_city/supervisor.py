#!/usr/bin/env python3
"""Simulator-only localization and public task visuals. Never teleports robots."""
import json
import os
import math
import sys
import time
from pathlib import Path
from controller import Supervisor
from task_visuals import render_panel, panel_values, render_speech_bubble, bubble_position
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path as NavPath
from course_overlay import NavigationOverlay, navigation_target
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def bubble(world, index, radius, color, sensors):
    # Flat translucent disc and a high-contrast rim, without physics or returns.
    points = []
    faces = []
    for k in range(64):
        angle = k * math.tau / 64
        for r in (radius-.022, radius):
            points.append(f'{r*math.cos(angle)} {r*math.sin(angle)} 0')
        n = (2*k+2) % 128
        faces.extend([2*k, 2*k+1, n+1, n, -1])
    world.getRoot().getField('children').importMFNodeFromString(-1, f"""
        DEF BUBBLE_{index} Transform {{ children [
          Shape {{ castShadows FALSE
            appearance DEF DISC_{index} PBRAppearance {{ baseColor {color} transparency .78 metalness 0 }}
            geometry Cylinder {{ radius {radius} height .002 subdivision 64 }} }}
          Shape {{ castShadows FALSE
            appearance DEF RIM_{index} PBRAppearance {{ emissiveColor {color} baseColor 0 0 0 metalness 0 }}
            geometry IndexedFaceSet {{
              coord Coordinate {{ point [ {', '.join(points)} ] }}
              coordIndex [ {' '.join(map(str,faces))} ] }} }}
        ] }}""")
    node = world.getFromDef(f'BUBBLE_{index}')
    for sensor in sensors:
        if sensor:
            node.setVisibility(sensor, False)
    return (node.getField('translation'),
            world.getFromDef(f'DISC_{index}').getField('baseColor'),
            world.getFromDef(f'RIM_{index}').getField('emissiveColor'),
            list(map(float, color.split())))


def show_speech_bubble(world, name, texture, sensors, width, height):
    # Horizontal panel facing the overhead course camera, with its tail
    # aligned to the task. No collision geometry or onboard sensor returns.
    world.getRoot().getField('children').importMFNodeFromString(-1, f"""
        DEF {name} Transform {{ children [
            Shape {{ castShadows FALSE
                appearance Appearance {{
                    material Material {{ diffuseColor 1 1 1 emissiveColor 1 1 1 }}
                    texture ImageTexture {{ url [ "{texture}" ] repeatS FALSE repeatT FALSE }}
                }}
                geometry IndexedFaceSet {{
                    coord Coordinate {{ point [ {-width/2} {-height} 0, {width/2} {-height} 0, {width/2} 0 0, {-width/2} 0 0 ] }}
                    coordIndex [ 0 1 2 3 -1 ]
                    texCoord TextureCoordinate {{ point [ 0 0, 1 0, 1 1, 0 1 ] }}
                    texCoordIndex [ 0 1 2 3 -1 ]
                }}
            }}
        ] }}
    """)
    marker = world.getFromDef(name)
    for sensor in sensors:
        if sensor:
            marker.setVisibility(sensor, False)
    return marker


def update_speech(world, obs, poses, sensors, markers, textures, eye):
    from disaster_city.work_course.gate import COLORS
    requests = {k: t for k, t in obs.get('tasks', {}).items()
                if t['kind'] == 'fire' and t.get('escalated') and t['state'] == 'paused'
                and t['arrived'] < t['minimum'] and obs.get('phase') == 'RUNNING'}
    labels = {f'SUPPORT_HELP_{k}': (None, t['xy']) for k, t in requests.items()}
    for r in obs.get('robots', []):
        task, slot = requests.get(r['task']), r['slot']
        if task is None or r['role'] != 'work' or not slot or slot >= len(task['work_positions']):
            continue
        i = r['id']
        # Use the actual Webots chassis pose each frame, not the task location
        # or the slower mission-state position.
        xy = poses[i]['xy']
        if math.dist(xy, task['work_positions'][slot]) > task.get('work_zone_radius', .18):
            labels[f'SUPPORT_GOING_{i}'] = (i, xy)
    for key in markers.keys() - labels.keys():
        markers.pop(key).remove()
    for key, (i, xy) in labels.items():
        going = i is not None
        width, height = (1.21, .51) if going else (1.05, .50)
        if key not in markers:
            if i not in textures:
                filename = f'support_going_{i+1}.png' if going else 'support_help.png'
                texture = Path(__file__).resolve().parent/'runtime'/filename
                render_speech_bubble(texture, "I'm going" if going else "HELP",
                                     robot=i, color=COLORS[i] if going else None)
                textures[i] = texture
            markers[key] = show_speech_bubble(world, key, textures[i], sensors, width, height)
        markers[key].getField('translation').setSFVec3f(
            bubble_position(xy, height, above=going, eye=eye))


def main():
    world=Supervisor();rclpy.init();node=rclpy.create_node('city_simulation_localization')
    tf=TransformBroadcaster(node);pub=node.create_publisher(String,'/disaster/sim_poses',10)
    cfg=json.loads((Path(os.environ.get('CITY_SCENARIO_DIR',str(Path(__file__).resolve().parent/'profiles/junyong_10_damage')))/'scenario.json').read_text())
    robots=[world.getFromDef(f'ROBOT{i+1}') for i in range(len(cfg['starts']))];odom={};observation={};visuals={}
    def receive(m):
        observation.clear();observation.update(json.loads(m.data))
    node.create_subscription(String,'/disaster/observation',receive,10)
    def set_mode(m):
        modes={'realtime':Supervisor.SIMULATION_MODE_REAL_TIME,'fast':Supervisor.SIMULATION_MODE_FAST}
        if m.data in modes:
            world.simulationSetMode(modes[m.data])
            node.get_logger().info('Simulation mode: '+m.data)
    node.create_subscription(String,'/disaster/simulation_mode',set_mode,10)
    for i in range(len(robots)):node.create_subscription(Odometry,f'/robot{i+1}/odom',lambda m,i=i:odom.update({i:m}),10)
    physical={}
    def physical_pose(m):
        physical.clear();physical.update(json.loads(m.data));physical['received']=time.monotonic()
    node.create_subscription(String,'/disaster/physical_pose',physical_pose,10)
    lasers=[r.getFromProtoDef('EXPLORATION_LIDAR') for r in robots]
    cameras = [r.getFromProtoDef('DISASTER_RGB') for i,r in enumerate(robots)
               if os.environ.get('CITY_YOLO') == '1' and cfg.get('course_search')
               and not (i == 0 and os.environ.get('CITY_MR') == '1')]
    navigation = []
    view = world.getFromDef('WORK_VIEW') if cfg.get('course_search') else None
    badges=[]
    bubbles=[]
    if cfg.get('merge_gate'):
        from disaster_city.work_course.gate import BUBBLE, warning_indices
    if cfg.get('course_search'):
        from disaster_city.work_course.gate import COLORS, three_robot_sim
        route_topic = 'course_path' if three_robot_sim(cfg) else 'plan'
        for i in range(len(robots)):
            color = ' '.join(map(str, COLORS[i]))
            world.getRoot().getField('children').importMFNodeFromString(-1,
                f'DEF LIMO_BADGE_{i} Transform {{ children [ Shape {{ appearance PBRAppearance {{ emissiveColor {color} }} geometry Sphere {{ radius .055 }} }} ] }}')
            badge=world.getFromDef(f'LIMO_BADGE_{i}')
            for sensor in lasers + cameras:
                if sensor:badge.setVisibility(sensor,False)
            badges.append(badge.getField('translation'))
            overlay = NavigationOverlay(world, i, color, lasers+cameras)
            navigation.append(overlay)
            node.create_subscription(NavPath, f'/robot{i+1}/{route_topic}', overlay.receive, 1)
            if cfg.get('merge_gate'):
                bubbles.append(bubble(world,i,BUBBLE,color,lasers+cameras))
        for i in range(len(cfg['tasks'])):
            incident=world.getFromDef(f'INCIDENT_{i}')
            for laser in lasers:
                if laser:incident.setVisibility(laser,False)
    # The real-room perimeter constrains only the physical robot. Virtual lidar
    # must agree with the virtual routing map, which permits crossing it.
    index=0
    while boundary:=world.getFromDef(f'REAL_ROOM_BOUNDARY_{index}'):
        for laser in lasers:
            if laser:boundary.setVisibility(laser,False)
        index+=1
    media=Path(os.environ['CITY_MEDIA_DIR']) if os.environ.get('CITY_MEDIA_DIR') else None
    if media:media.mkdir(parents=True,exist_ok=True)
    speech_bubbles = {}
    speech_textures = {}
    recording=False;recorded=False;stopped=False;last_shot=-15.;last_event_shot='';final_frames=0
    tick=0
    while world.step(int(world.getBasicTimeStep()))!=-1:
        for _ in range(8):rclpy.spin_once(node,timeout_sec=0.)
        tick+=1
        if tick%5:continue
        now=world.getTime(); poses=[]
        gate=observation.get('gate',{})
        red=warning_indices([r.getPosition()[:2] for r in robots]) if bubbles else set()
        if os.environ.get('CITY_MR')=='1' and physical.get('valid') and time.monotonic()-physical.get('received',0)<.6:
            p=physical['pose'];robots[0].getField('translation').setSFVec3f([p[0],p[1],.145]);robots[0].getField('rotation').setSFRotation([0.,0.,1.,p[2]])
        for i,r in enumerate(robots):
            p=r.getPosition();mat=r.getOrientation();yaw=math.atan2(mat[3],mat[0]);vel=r.getVelocity()
            if badges:badges[i].setSFVec3f([p[0],p[1],p[2]+.29])
            if bubbles:
                center, disc, rim, color = bubbles[i]
                center.setSFVec3f([p[0],p[1],.018])
                disc.setSFColor([1.,.04,.02] if i in red else color)
                rim.setSFColor([1.,.02,.01] if i in red else color)
            poses.append(dict(xy=p[:2],yaw=yaw,speed=math.hypot(vel[0],vel[1]),velocity=vel[:2]))
            if i in odom and not (i==0 and os.environ.get('COURSE_REAL_DDS')=='1'):
                o=odom[i];q=o.pose.pose.orientation;oy=2*math.atan2(q.z,q.w);a=yaw-oy
                ox,oyp=o.pose.pose.position.x,o.pose.pose.position.y
                t=TransformStamped();t.header.frame_id='map';t.child_frame_id=f'robot{i+1}/odom'
                t.header.stamp.sec=int(now);t.header.stamp.nanosec=int((now-int(now))*1e9)
                t.transform.translation.x=p[0]-math.cos(a)*ox+math.sin(a)*oyp
                t.transform.translation.y=p[1]-math.sin(a)*ox-math.cos(a)*oyp
                t.transform.rotation.z=math.sin(a/2);t.transform.rotation.w=math.cos(a/2)
                tf.sendTransform(t)
        pub.publish(String(data=json.dumps(dict(time_s=now,robots=poses))))
        if navigation and tick%10 == 0:
            active = observation.get('phase') == 'RUNNING'
            for robot in observation.get('robots', []):
                i = robot['id']
                target = navigation_target(robot, observation.get('passing')) if active else None
                navigation[i].update(poses[i]['xy'], target)
        if cfg.get('course_search') and (speech_bubbles or any(
                t.get('escalated') and t['state']=='paused'
                for t in observation.get('tasks', {}).values())):
            eye = view.getField('position').getSFVec3f() if view else None
            update_speech(world, observation, poses, lasers+cameras, speech_bubbles, speech_textures, eye)
        if tick%25:continue
        if (tick == 400 or tick%1000==0) and os.environ.get('CITY_AUTO_SCREENSHOTS','0')=='1':
            world.exportImage(str(Path(__file__).resolve().parent/'runtime/webots.png'),90)
        world.setLabel(0,f'URBAN DISASTER | {len(robots)} LIMO | '+('KNOWN TASKS' if cfg.get('tasks_known') else 'HIDDEN TASKS'),.02,.02,.035,0xFFFFFF,0,'Arial')
        world.setLabel(1,f"{observation.get('phase','PREPARING')} | {observation.get('time_s',0):.0f}s | {observation.get('policy','Preparing policy')}",.02,.065,.029,0xFFFFFF,0,'Arial')
        complete=sum(t['state']=='done' for t in observation.get('tasks',{}).values())
        world.setLabel(2,f"Tasks complete {complete}/{len(cfg['tasks'])} | fire workload grows until suppression",.02,.105,.024,0xFFFFFF,0,'Arial')
        if badges:
            world.setLabel(0,'LIMO | Outdoor search',.02,.02,.035,0xFFFFFF,0,'Arial')
            world.setLabel(2,f'Outdoor tasks | Completed {complete}/{len(cfg["tasks"])}',.02,.105,.024,0xFFFFFF,0,'Arial')
            real=os.environ.get('CITY_MR')=='1'
            world.setLabel(3,'LIMO 1 | '+('REAL (live twin)' if real and physical.get('valid') and time.monotonic()-physical.get('received',0)<1 else 'REAL (waiting for pose)' if real else 'SIM (hardware start)'),.02,.145,.028,0x19D9FF,0,'Arial')
            world.setLabel(4,'LIMO 2 | '+'VIRTUAL',.02,.185,.028,0xE633CC,0,'Arial')
            if len(robots) == 3:
                world.setLabel(7,'LIMO 3 | VIRTUAL',.02,.225,.028,0xFFC20A,0,'Arial')
            if bubbles:
                stage = gate.get('stage','')
                title = {'approach':'APPROACH', 'yield':'MOVING ASIDE',
                         'pass':'LIMO 2 PASSING', 'resume':'LIMO 1 FOLLOWING',
                         'done':'EXPLORING', 'blocked':'NO SAFE PATH'}.get(stage,'READY')
                if stage == 'yield' and gate.get('yielding') is not None:
                    title = f"LIMO {gate['yielding']+1} {title}"
                passing = observation.get('passing')
                if passing:
                    title = f"LIMO {passing['robot']+1} MOVING ASIDE | LIMO {passing['other']+1} PASSING"
                world.setLabel(6, ('CONFLICT | ' if red else '')+title, .02,.28,.032,
                               0xFF4338 if red else 0x19D9FF if stage == 'yield' else 0xFFFFFF,0,'Arial')
            fire=next((j for j in observation.get('tasks',{}).values()
                       if j['kind']=='fire' and j['state']!='done'), None)
            if fire:
                status=('EXTINGUISHING' if fire['state']=='working' else
                        'FIRE GREW - SUPPORT NEEDED' if fire.get('escalated') else 'ASSEMBLING')
                crew=fire['arrived']
                world.setLabel(5,f"FIRE | {crew}/{fire['minimum']} | {status} | {100*fire['progress_s']/fire['seconds']:.0f}%",
                               .02,.33,.032,0xFF8A60 if fire.get('escalated') and fire['state']=='paused' else 0xFFD77A,0,'Arial')
            else:
                world.setLabel(5, '', .02, .33, .032, 0xFFD77A, 0, 'Arial')
        if os.environ.get('CITY_MR')=='1' and not cfg.get('course_search'):
            bounds=cfg['robot_goal_bounds']['0'];size=f'{bounds[2]-bounds[0]:.2f} x {bounds[3]-bounds[1]:.2f} m'
            world.setLabel(3,'MR ROBOT 1 | '+size+' | 1:1 | '+('CONNECTED' if physical.get('valid') else 'WAITING REAL POSE'),.02,.145,.023,0xA9D5B5,0,'Arial')
        if cfg.get('regional_exploration'):
            zones=observation.get('regions',[])
            finished=sum(z['visited']==z['total'] for z in zones)
            world.setLabel(2,f"Regions {finished}/9 | Inspected {len(observation.get('surveyed',[]))}/{len(cfg['survey'])} | Discovered {len(observation.get('tasks',{}))} | Complete {complete}",.02,.105,.024,0xFFFFFF,0,'Arial')
        if media:
            phase=observation.get('phase');elapsed=observation.get('time_s',0.)
            if phase=='RUNNING' and not recorded and os.environ.get('CITY_NATIVE_RECORDING','1')=='1':
                movie_speed=max(1,int(os.environ.get('CITY_RECORDING_SPEED','4')))
                world.movieStartRecording(str(media/f'webots_full_{movie_speed}x.mp4'),1920,1080,0,85,movie_speed,True)
                recording=True;recorded=True
            event=next((e for e in reversed(observation.get('events',[])) if e['kind'] in ('started','fire_escalated','resumed','completed','team_released')),None)
            signature=json.dumps(event,sort_keys=True) if event else ''
            if phase=='RUNNING' and (elapsed-last_shot>=15. or (signature and signature!=last_event_shot)):
                tag=(event['kind']+'_'+str(event.get('task','team'))) if signature!=last_event_shot and event else 'overview'
                name=f'{elapsed:07.1f}_{tag}'
                world.exportImage(str(media/(name+'.png')),100)
                (media/(name+'.json')).write_text(json.dumps(observation,indent=2))
                last_shot=elapsed;last_event_shot=signature
            # Let task textures render before capturing the terminal frame.
            final_frames=final_frames+1 if phase in ('COMPLETE','TIME_LIMIT','BATTERY_FAILURE') else 0
            if recording and (final_frames>=3 or (media/'stop_recording').exists()):
                world.exportImage(str(media/'final.png'),100)
                (media/'final_state.json').write_text(json.dumps(observation,indent=2))
                world.movieStopRecording();recording=False;stopped=True
            if stopped and world.movieIsReady():
                (media/'recording_status.json').write_text(json.dumps(dict(ready=True,failed=world.movieFailed(),phase=phase)))
                stopped=False
                if os.environ.get('CITY_EXIT_AFTER_RECORDING')=='1':
                    world.simulationQuit(0)
        for key,task in observation.get('tasks',{}).items():
            if cfg.get('course_search') and task['state']=='done':
                for prefix in ('INCIDENT_', 'TASK_'):
                    marker=world.getFromDef(prefix+key)
                    if marker:marker.remove()
                visuals.pop(key,None)
                continue
            signature=panel_values(task)
            if key in visuals and visuals[key]['signature']==signature:continue
            if cfg.get('course_search') and task['kind']=='fire':
                incident=world.getFromDef('INCIDENT_'+key)
                if incident and task.get('escalated'):
                    flame=world.getFromDef('FLAME_'+key)
                    flame_pose=world.getFromDef('FLAME_POSE_'+key)
                    if flame and flame_pose:
                        flame.getField('bottomRadius').setSFFloat(.216)
                        flame.getField('height').setSFFloat(.576)
                        flame_pose.getField('translation').setSFVec3f([0.,0.,.288])
            x,y=task['xy']
            old=visuals.get(key,{})
            revision=old.get('revision',0)+1
            texture=Path(__file__).resolve().parent/'runtime'/f'task_{key}_{revision}.png'
            render_panel(task,texture)
            if key not in visuals:
                sphere='' if task.get('mr_area') else 'Shape { appearance PBRAppearance { baseColor 0.85 0.55 0.22 transparency 0.65 roughness 1 } geometry Sphere { radius 0.5 } castShadows FALSE }'
                world.getRoot().getField('children').importMFNodeFromString(-1,f'''DEF TASK_{key} Transform {{ translation {x} {y} 0.55 children [
                  {sphere}
                  Transform {{ translation 0 1.1 1.0 children [ Shape {{
                    appearance Appearance {{ material Material {{ diffuseColor 1 1 1 emissiveColor 1 1 1 }}
                      texture DEF TASK_TEXTURE_{key} ImageTexture {{ url [ "{texture}" ] repeatS FALSE repeatT FALSE }} }}
                    geometry IndexedFaceSet {{ coord Coordinate {{ point [ -1.9 -0.65 0, 1.9 -0.65 0, 1.9 0.65 0, -1.9 0.65 0 ] }}
                      coordIndex [ 0 1 2 3 -1 ] texCoord TextureCoordinate {{ point [ 0 0, 1 0, 1 1, 0 1 ] }}
                      texCoordIndex [ 0 1 2 3 -1 ]  }} castShadows FALSE
                  }} ] }} ] }}''')
                marker=world.getFromDef('TASK_'+key)
                if task.get('mr_area') or cfg.get('course_search'):marker.getField('scale').setSFVec3f([.45,.45,.45])
                for sensor in lasers + cameras:
                    if sensor:marker.setVisibility(sensor,False)
                field=world.getFromDef('TASK_TEXTURE_'+key).getField('url')
            else:
                field=old['field'];field.setMFString(0,str(texture))
            visuals[key]=dict(signature=signature,revision=revision,field=field)
            # Unique URLs force texture refresh; retain recent files while rendering.
            if revision>3:
                (texture.parent/f'task_{key}_{revision-3}.png').unlink(missing_ok=True)
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
