"""Team BT, per-robot asynchronous Nav2 executors and public state service."""
import os
import json
import math
from pathlib import Path
from collections import deque
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav2_msgs.action import NavigateToPose, FollowPath
from nav_msgs.msg import OccupancyGrid
import array
from lifecycle_msgs.msg import TransitionEvent
from lifecycle_msgs.srv import GetState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist,Point,PoseStamped
from visualization_msgs.msg import Marker,MarkerArray
from webots_ros2_limo.exploration_bt import Leaf,sequence,Status
from .engine import Mission
from .grid import CityGrid
from .policy import Baseline
from .work_course import PEER_MAP_RADIUS
from .work_course.gate import COLORS, three_robot_course

ROOT=Path(__file__).resolve().parent


class Runtime(Node):
    def __init__(self):
        super().__init__('city_task_manager',parameter_overrides=[])
        profile=Path(os.environ.get('CITY_SCENARIO_DIR',str(ROOT/'profiles/junyong_10_damage')))
        self.cfg=json.loads((profile/'scenario.json').read_text())
        self.course = self.cfg.get('course_search',False)
        self.course_real = self.course and os.environ.get('CITY_MR')=='1'
        self.manual_start = self.course and self.cfg.get('phase2_manual_start', False)
        if self.course_real:
            self.replica_pose = (self.cfg['starts'][0], self.cfg.get('start_yaws', [math.pi/2])[0])
        if self.course:
            from .work_course.mapping import CourseMap
            self.grid=CourseMap(profile/'city.pgm')
        else:
            self.grid=CityGrid(profile/'city.pgm')
        self.physical=None
        if os.environ.get('CITY_MR')=='1' and not self.course:
            from .mixed_reality import PhysicalRobot
            self.physical=PhysicalRobot(profile)
        self.physical_pub=self.create_publisher(String,'/disaster/physical_pose',10)
        from .plugins import load_policy
        self.truth=CityGrid(profile/'truth.pgm') if self.cfg.get('prior_excludes_incidents') else self.grid
        if os.environ.get('CITY_YOLO')=='1':self.cfg.update(tasks_known=False,yolo_discovery=True)
        if self.course and self.cfg.get('yolo_discovery'):
            self.cfg['camera_robots'] = list(range(int(self.course_real), len(self.cfg['starts'])))
            self.camera_poses = deque(maxlen=100)
        self.engine=Mission(self.cfg,self.grid,self.truth)
        if self.cfg.get('yolo_discovery'):
            self.create_subscription(String,'/disaster/yolo_confirmed',self.detected,10)
        from .perception import RangeObservation
        self.perception=RangeObservation(self.grid,self.truth,self.cfg.get('perception_radius',3.)) if self.cfg.get('prior_excludes_incidents') else None
        self.perception_at=-1e9
        if self.course:
            from .work_course.search import Search
            from .work_course.sensors import ScanInput
            self.search=Search(self.engine)
            self.course_saved=False
            self.last_activities={}
            if self.manual_start:
                self.get_logger().info('리모들이 2단계 시작을 기다립니다.')
            else:
                self.get_logger().info('방 안 사람 구조·화재 진화 완료. 리모들이 문 밖에서 수색을 시작합니다.')
            self.policy=self.search.policy
            self.sensors=ScanInput(self,self.course_real,track_real_pose=self.course_real and self.manual_start)
        else:
            self.policy=load_policy(self.grid,self.cfg,
                allocator=os.environ.get('CITY_ALLOCATOR'), model=os.environ.get('CITY_PPO_MODEL'))
        if os.environ.get('CITY_DEMO_REAL_DEBRIS_FIRST') == '1':
            from .demo_sequence import RealDebrisFirst
            self.policy = RealDebrisFirst(self.policy, self.grid, self.cfg)
        self.engine.policy_name=getattr(self.policy,'policy_name','BASELINE | nearest feasible team')
        count=len(self.cfg['starts'])
        self.passing = None
        if self.course and not self.course_real and three_robot_course(self.cfg):
            from nav_msgs.msg import Path as NavPath
            from .work_course.passing import Passing
            self.passing = Passing(self.engine)
            self.follow_clients = [ActionClient(self, FollowPath, f'/robot{i+1}/follow_path')
                                   for i in range(count)]
            self.route_pubs = [self.create_publisher(NavPath, f'/robot{i+1}/course_path', 1)
                               for i in range(count)]
            for i in range(count):
                self.create_subscription(NavPath, f'/robot{i+1}/plan',
                                         lambda msg, i=i: self.receive_plan(i, msg), 1)
        self.nav_clients=[]
        self.nav_states=[False]*count
        self.nav_state_clients=[]
        self.nav_checks={};self.nav_check_at=-1e9
        for i in range(count):
            nav=f'/robot{i+1}/navigate_to_pose'
            navigator=f'/robot{i+1}/bt_navigator'
            if self.course_real and i==0:
                nav=os.getenv('COURSE_REAL_NAV','/navigate_to_pose')
                navigator=os.getenv('COURSE_REAL_BT','/bt_navigator')
            self.nav_clients.append(ActionClient(self,NavigateToPose,nav))
            self.nav_state_clients.append(self.create_client(GetState,navigator+'/get_state'))
            self.create_subscription(TransitionEvent,navigator+'/transition_event',
                lambda m,i=i:self.nav_states.__setitem__(i,m.goal_state.id==3),10)
        self.stops=[self.create_publisher(Twist,f'/robot{i+1}/cmd_vel_raw',10) for i in range(len(self.cfg["starts"]))]
        self.handles={};self.versions={};self.sending=set();self.progress={};self.last_pose=-1e9
        self.last_time=None;self.plan_at=-1e9;self.pub_at=-1e9;self.started=False;self.event_index=0
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher=self.create_publisher(String,'/disaster/observation',qos)
        self.markers=self.create_publisher(MarkerArray,'/disaster/markers',qos)
        self.navigation_maps = [
            self.create_publisher(OccupancyGrid, f'/robot{i+1}/course_navigation_map', qos)
            for i in range(len(self.engine.robots)) if self.course
        ]
        self.map_pub=self.create_publisher(OccupancyGrid,'/disaster/observed_map',qos)
        self.publish_map()
        self.create_subscription(String,'/disaster/sim_poses',self.pose,10)
        self.team=sequence('TeamBT',Leaf('FreshFleet',self.fresh),self.search.tree if self.course else Leaf('AssignFromPublicState',self.plan))
        self.robot_trees=[sequence(f'Robot{i+1}BT',Leaf('Nav2Ready',lambda i=i:Status.SUCCESS if self.nav_ready(i) else Status.RUNNING),
                          Leaf('ExecuteSurveyWorkOrCharge',lambda i=i:self.execute(i))) for i in range(len(self.cfg["starts"]))]
        self.engine_tick_at=-1e9
        self.pair=None
        self.preparation=None
        self.last_prepare_problem=''
        if self.manual_start:
            self.start_service=self.create_service(Trigger,'/disaster/phase2/start',self.start_phase2)
            if os.getenv('COURSE_PAIRED') == '1':
                from .work_course.paired import Pair
                pose = self.cfg['phase2_prepared_pose']
                self.engine.pair = self.pair = Pair(pose, self.search.next_exit_waypoint(0,pose[:2]))
                self.pair_timer = self.create_timer(.15, self.pair_tick,
                    clock=Clock(clock_type=ClockType.STEADY_TIME))
                self.stop_service = self.create_service(Trigger, '/disaster/phase2/stop', self.stop_pair)
            if self.course_real:
                from .work_course.phase2_preparation import Phase2Preparation
                self.preparation=Phase2Preparation(self,os.getenv('COURSE_REAL_NAV','/navigate_to_pose'))
                prepared=self.cfg.get('phase2_prepared_pose')
                if prepared is not None:
                    self.preparation.capture(tuple(prepared),self.search.next_exit_waypoint(0,prepared[:2]))
                self.prepare_service=self.create_service(Trigger,'/disaster/phase2/prepare',self.prepare_phase2)
        self.create_timer(.2,self.tick)
        if self.course_real:
            self.create_timer(.2,self.course_watchdog,clock=Clock(clock_type=ClockType.STEADY_TIME))
        if self.physical:self.create_timer(.1,self.physical_tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def fleet_ready(self):
        return (self.fresh()==Status.SUCCESS and all(self.nav_states)
                and all(self.nav_ready(i) for i in range(len(self.nav_clients))))

    def prepare_phase2(self, _request, response):
        if self.started:
            response.message='2단계는 이미 주행 중입니다.'
            return response
        reading, problem=self.sensors.latest_real_pose()
        if reading is None:
            self.preparation.capture(None)
            response.message=problem
            return response
        _,pose=reading
        target=self.search.next_exit_waypoint(0,pose[:2])
        self.preparation.capture(pose,target)
        response.success=True
        response.message=(f'실물 출발 자세 저장: x={pose[0]:.3f}, y={pose[1]:.3f}, '
                          f'yaw={math.degrees(pose[2]):.1f}°. 출구 경로를 확인합니다.')
        return response

    def mixed_start_problem(self):
        reading, problem=self.sensors.latest_real_pose()
        if reading is None:
            return problem
        problem=self.preparation.pose_problem(reading[1])
        if problem:
            return problem
        now=time.monotonic()
        for i,topic in enumerate(self.sensors.topics):
            if now-self.sensors.received[i]>1.:
                return f'{topic} 스캔 미수신.'
            if now-self.sensors.last[i]>1.:
                return self.sensors.scan_error[i] or f'{topic} 스캔의 공유 지도 반영 대기.'
        if self.fresh()!=Status.SUCCESS:
            return '실물 또는 Webots 자세 갱신 대기.'
        for i in range(len(self.nav_clients)):
            if not self.nav_states[i]:
                return f'리모 {i+1} bt_navigator 비활성 또는 미연결.'
            if not self.nav_ready(i):
                return f'리모 {i+1} NavigateToPose 서버 미연결.'
        if self.engine.robots[0]['speed']>=.045:
            return '실물 리모가 정지할 때까지 대기.'
        return ''

    def pair_problem(self):
        if self.pair.fault or self.pair.problem:
            return self.pair.fault or self.pair.problem
        if self.pair.state != 'ready' or time.monotonic() >= self.pair.deadline:
            return '실물 준비 응답 대기'
        if not self.fleet_ready():
            for i in range(len(self.nav_clients)):
                if not self.nav_states[i] or not self.nav_ready(i):
                    return f'가상 리모{i+1} Nav2 활성화 대기'
                if time.monotonic()-self.sensors.last[i] > 1.:
                    return self.sensors.scan_error[i] or f'가상 리모{i+1} LiDAR 지도 반영 대기'
            return 'Webots 위치 갱신 대기'
        lead = self.engine.robots[0]
        start = self.cfg['phase2_prepared_pose']
        if (math.dist(lead['xy'], start[:2]) > .15 or lead['speed'] >= .045
                or abs(math.remainder(lead['yaw']-start[2],math.tau)) > math.radians(25)):
            return (f"가상 리모1이 준비 자세와 다릅니다. 위치 차이 {math.dist(lead['xy'],start[:2]):.2f}m, "
                    f"방향 차이 {math.degrees(math.remainder(lead['yaw']-start[2],math.tau)):.1f}°, "
                    f"속도 {lead['speed']:.2f}m/s")
        return self.search.gate.start_problem() if self.search.gate else ''

    def stop_pair(self, _request, response):
        self.halt_pair('사용자 정지 요청')
        response.success = True
        response.message = '정지를 요청했습니다. 실물 취소 결과는 paired 상태를 확인하세요.'
        return response

    def halt_pair(self, reason):
        self.pair.stop(reason)
        if self.engine.phase == 'PAIR_STOPPED':
            return
        self.engine.phase = 'PAIR_STOPPED'
        self.engine.event('pair_stopped', reason=reason, command=self.pair.version,
                          state=self.pair.state, target=self.engine.robots[0]['target'])
        self.get_logger().error('공동 주행 중단: ' + reason)
        for i, pub in enumerate(self.stops):
            self.engine.assign(i, 'idle')
            if i in self.handles:
                self.handles[i].cancel_goal_async()
            pub.publish(Twist())

    def pair_tick(self):
        now = time.monotonic()
        if self.started and self.engine.phase == 'RUNNING':
            if now-self.engine_tick_at > 1.5 or self.fresh() != Status.SUCCESS or not self.nav_ready(0):
                self.halt_pair('Webots 또는 가상 센서·Nav2 갱신 중단')
        elif self.started and self.engine.phase != 'PAIR_STOPPED':
            self.pair.stop('시연 종료')
        previous = self.pair.state
        self.pair.pump(now)
        if self.pair.state != previous:
            self.get_logger().info(f'실물 명령 {self.pair.version}: {self.pair.state}')
        if self.pair.fault and self.engine.phase in ('RUNNING', 'PREPARING', 'WAITING_FOR_START'):
            self.halt_pair(self.pair.fault)

    def start_phase2(self, _request, response):
        if self.started:
            response.message='2단계는 이미 시작됐습니다.'
            return response
        if self.pair:
            problem = self.pair_problem()
            if problem:
                response.message = problem
                return response
        elif self.preparation is not None:
            problem=self.mixed_start_problem() or self.preparation.path_problem()
            if problem:
                response.message=problem
                return response
        elif not self.fleet_ready():
            response.message='아직 시작할 수 없습니다. 위치·LiDAR·Nav2가 준비되면 다시 요청하세요.'
            return response
        else:
            lead=self.engine.robots[0]
            error=math.remainder(lead['yaw']-self.cfg['start_yaws'][0],math.tau)
            if (math.dist(lead['xy'],self.cfg['starts'][0])>.15
                    or abs(error)>math.radians(25) or lead['speed']>=.045):
                response.message='리모 1을 지도 기준 문 앞 시작점에 세우고 바깥을 향하게 해주세요.'
                return response
        if self.search.gate and not self.pair:
            problem = self.search.gate.start_problem()
            if problem:
                response.message = problem
                return response
        self.last_time=self.get_clock().now().nanoseconds/1e9
        self.begin_mission()
        response.success=True
        response.message=('합류 시연 시작. 리모들이 새 통로에 접근합니다.' if self.search.gate else
                          '2단계 시작. 리모 1이 먼저 출구를 통과합니다.')
        return response

    def begin_mission(self):
        self.started=True
        self.engine.phase='RUNNING'
        self.get_logger().info('All configured Nav2 servers ready; city mission started')

    def course_watchdog(self):
        # A paused Webots clock must also cancel the real robot's wall-clock action.
        if self.started and (time.monotonic()-self.engine_tick_at>1. or self.fresh()!=Status.SUCCESS):
            self.engine.assign(0,'idle')
            self.execute(0)

    def physical_tick(self):
        if self.physical:
            p=self.physical.pose();valid=p is not None
            if valid:self.engine.pose(0,p[:2],p[2],self.physical.speed)
            else:self.engine.robots[0]['ready']=False
            self.nav_states[0]=self.physical.ready()
            self.physical_pub.publish(String(data=json.dumps(dict(valid=valid,pose=p,reason=self.physical.link.status.get('reason'),fault=self.physical.fault))))
            if self.started and self.engine.phase=='RUNNING' and time.monotonic()-self.engine_tick_at<1.5:
                self.physical.execute(self.engine)
            else:self.physical.stop()

    def nav_ready(self,i):
        return self.physical.ready() if self.physical and i==0 else self.nav_clients[i].server_is_ready()

    def detected(self, message):
        from .yolo_trigger import TASK_KIND, associate
        if self.engine.phase!='RUNNING' or time.monotonic()-self.last_pose>1.:return
        try:
            d=json.loads(message.data);robot=d['robot'];kind=d['kind']
            stamp=float(d['stamp'])
            age=self.get_clock().now().nanoseconds/1e9-stamp
            if not isinstance(robot,int) or not 0<=robot<len(self.engine.robots) or not 0<=age<=1.5:return
            if self.course:
                if (robot not in self.cfg['camera_robots'] or not self.search.exited(robot)
                        or kind not in {'person','fire'} or not self.camera_poses):
                    return
                pose_time, poses = min(self.camera_poses, key=lambda entry: abs(entry[0]-stamp))
                if abs(pose_time-stamp) > .15:
                    return
                index=associate(self.engine,kind,robot,float(d['center']),pose=poses[robot],course=True)
            elif kind in TASK_KIND:
                index=associate(self.engine,kind,robot,float(d['center']))
            else:
                return
        except (KeyError,TypeError,ValueError):return
        if index is not None and self.engine.discover(index,'yolo',robot):
            self.plan_at=-1e9
            if self.course:
                self.search.next_decision=self.engine.time

    def publish_map(self):
        m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg()
        m.info.resolution=float(self.grid.resolution);m.info.width=self.grid.image.width;m.info.height=self.grid.image.height
        m.info.origin.position.x=float(self.grid.origin[0]);m.info.origin.position.y=float(self.grid.origin[1]);m.info.origin.orientation.w=1.
        import numpy as np
        pixels=np.asarray(self.grid.image)[::-1]
        m.data=array.array('b',(np.where(pixels==205,-1,np.where(pixels<200,100,0)) if self.course else np.where(pixels<200,100,0)).astype('int8').tobytes())
        self.map_pub.publish(m)
        for i, publisher in enumerate(self.navigation_maps):
            navigation = np.frombuffer(m.data, dtype=np.int8).reshape(pixels.shape).copy()
            for j, peer in enumerate(self.engine.robots):
                if j == i or not peer['ready']:
                    continue
                x, y = peer['xy']
                # Keep the moving chassis (20 cm half-diagonal + one cell)
                # in both costmaps, without the stationary peer's wide margin.
                crossing = self.passing and self.passing.compact_mask(i, j)
                radius = .25 if crossing else PEER_MAP_RADIUS
                navigation[((self.grid.x-x)**2 + (self.grid.y-y)**2 <= radius**2)[::-1]] = 100
            peer_map = OccupancyGrid(header=m.header, info=m.info)
            peer_map.data = array.array('b', navigation.tobytes())
            publisher.publish(peer_map)

    def pose(self,m):
        data=json.loads(m.data);self.last_pose=time.monotonic()
        if self.course and self.cfg.get('yolo_discovery'):
            self.camera_poses.append((data['time_s'], data['robots']))
        for i,r in enumerate(data['robots']):
            if self.course_real and i==0:
                self.replica_pose=(r['xy'],r['yaw'])
                continue
            if self.physical and i==0:continue
            self.engine.pose(i,r['xy'],r['yaw'],r['speed'])

    def fresh(self):
        if self.course_real and time.monotonic()-self.sensors.last_real_tf>1.:
            return Status.RUNNING
        if self.course and any(time.monotonic()-t>1. for t in self.sensors.last):return Status.RUNNING
        return Status.SUCCESS if time.monotonic()-self.last_pose<1. and all(r['ready'] for r in self.engine.robots) else Status.RUNNING

    def plan(self):
        if self.engine.time<self.plan_at+self.cfg.get("decision_period_s",1.):return Status.SUCCESS
        self.plan_at=self.engine.time
        proposals=self.policy.decide(self.engine.observe())
        if hasattr(self.policy,'last_action'):
            self.engine.event('policy_action',action=self.policy.last_action)
        for i,role,target,task,slot in proposals:
            if role=='release_team':self.engine.release_team(task)
            elif role=='charge_request':self.engine.charge(i)
            else:self.engine.assign(i,role,target,task,slot)
        return Status.SUCCESS

    def receive_plan(self, i, msg):
        if msg.header.frame_id != 'map' or self.passing.route(i):
            return
        self.passing.plan(i, msg.poses)
        self.route_pubs[i].publish(msg)

    def follow_goal(self, i, route):
        goal = FollowPath.Goal()
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.get_clock().now().to_msg()
        for k, (x,y) in enumerate(route):
            p = PoseStamped()
            p.header = goal.path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            a, b = route[max(0,k-1)], route[min(len(route)-1,k+1)]
            yaw = math.atan2(b[1]-a[1], b[0]-a[0])
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            goal.path.poses.append(p)
        self.route_pubs[i].publish(goal.path)
        return goal

    def execute(self,i):
        if self.physical and i==0:
            return Status.RUNNING
        r=self.engine.robots[i];version=r['version']
        if i in self.sending:return Status.RUNNING
        paired = self.pair is not None and i == 0
        if (not paired or self.pair.version == version) and r['role']=='work' and self.engine.jobs.get(r['task'],{}).get('work_zone_radius') is not None:
            if self.engine.in_work_area(r):
                # End navigation at the service surface, then wait for actual stopping/quorum.
                if i in self.handles:
                    handle=self.handles.pop(i);self.sending.add(i)
                    handle.cancel_goal_async().add_done_callback(lambda _,i=i:self.sending.discard(i))
                self.versions[i]=version;r['nav_status']='work_area'
                self.stops[i].publish(Twist())
                return Status.RUNNING
            if r['nav_status']=='work_area':
                if paired:
                    self.halt_pair('가상 리모1이 작업 구역을 이탈했습니다.')
                    return Status.FAILURE
                self.versions.pop(i,None)
        route = self.passing.route(i) if self.passing else None
        command = (version, 'follow') if route else version
        if self.versions.get(i)!=command:
            if i in self.handles:
                if self.course and not self.course_real:
                    # Cancel acknowledgement can precede the old goal's result.
                    # Keep the handle until done() so the next goal cannot be
                    # canceled or marked arrived by the previous Nav2 action.
                    self.sending.add(i)
                    self.handles[i].cancel_goal_async()
                    return Status.RUNNING
                handle=self.handles.pop(i);self.sending.add(i)
                def cancelled(_):self.sending.discard(i)
                handle.cancel_goal_async().add_done_callback(cancelled)
                return Status.RUNNING
            self.versions[i]=command
            if r['target'] is None:self.stops[i].publish(Twist());return Status.SUCCESS
            temporary = self.passing.temporary(i) if self.passing else None
            if route:
                client = self.follow_clients[i]
                if not client.server_is_ready():
                    self.passing.release('controller_unavailable')
                    return Status.RUNNING
                goal = self.follow_goal(i, route)
            else:
                client = self.nav_clients[i]
                goal=NavigateToPose.Goal();goal.pose.header.frame_id='map'
                if self.course and three_robot_course(self.cfg) and not self.search.exited(i):
                    goal.behavior_tree = str(ROOT/'runtime/sim3_gate.xml')
                target = temporary or r['target']
                goal.pose.pose.position.x=float(target[0]);goal.pose.pose.position.y=float(target[1])
                yaw=math.atan2(target[1]-r['xy'][1],target[0]-r['xy'][0])
                goal.pose.pose.orientation.z=math.sin(yaw/2);goal.pose.pose.orientation.w=math.cos(yaw/2)
            # A Webots controller switch is not a new physical command.
            if paired and self.pair.version != version:
                if route or temporary:
                    self.halt_pair('실물과 아바타의 목표 번호가 다릅니다.')
                    return Status.FAILURE
                try:
                    self.pair.dispatch(version, [float(r['target'][0]), float(r['target'][1]), yaw],
                                       doorway=self.search.is_door_waypoint(r['target']))
                except RuntimeError as exc:
                    self.halt_pair(str(exc))
                    return Status.FAILURE
            self.sending.add(i);self.progress[i]=(self.engine.time,list(r['xy']))
            def obsolete():
                return (r['version'] != version or
                        (self.passing and self.passing.route(i) is not route))

            def failed():
                if obsolete():
                    return
                if route:
                    self.passing.release('path_blocked')
                elif temporary:
                    self.passing.resume('unreachable')
                elif paired:
                    self.halt_pair('가상 리모1 Nav2 목표 실패')
                else:
                    self.engine.failed(i,version)
            def accepted(f):
                self.sending.discard(i)
                try:h=f.result()
                except Exception:failed();return
                if not h.accepted:failed();return
                if self.pair and (self.pair.fault or r['version'] != version):
                    h.cancel_goal_async()
                    return
                self.handles[i]=h;r['nav_status']='navigating'
                def done(f):
                    if self.handles.get(i) is h:
                        self.handles.pop(i,None)
                        self.sending.discard(i)
                    if obsolete():return
                    try:status=f.result().status
                    except Exception:status=6
                    if paired and r['nav_status']=='work_area':return
                    if status==4:
                        r['nav_status']='aside' if temporary else 'arrived'
                        if route:
                            self.versions[i]=version
                    elif status!=5 or paired:failed()
                h.get_result_async().add_done_callback(done)
            client.send_goal_async(goal).add_done_callback(accepted)
        # Applies ONLY while actually navigating, never gathering/working/charging.
        if r['nav_status']=='navigating' and r['state']=='moving' and i in self.progress:
            since,p=self.progress[i]
            if math.dist(p,r['xy'])>.15:self.progress[i]=(self.engine.time,list(r['xy']))
            elif route and self.engine.time-since>10.:
                self.passing.release('no_progress')
            elif self.engine.time-since>45.:
                if paired:self.halt_pair('가상 리모1 이동 시간 초과')
                else:self.engine.failed(i,version)
        return Status.RUNNING if r['target'] is not None else Status.SUCCESS

    def tick(self):
        # Transition events may precede discovery while a PPO model is loading.
        # Verify actual lifecycle state until startup, without changing that state.
        wall=time.monotonic()
        self.engine_tick_at=wall
        if not self.started and wall-self.nav_check_at>=2.:
            self.nav_check_at=wall
            for i,client in enumerate(self.nav_state_clients):
                if self.physical and i==0:continue
                if i in self.nav_checks or not client.service_is_ready():continue
                future=client.call_async(GetState.Request());self.nav_checks[i]=(future,wall)
                def checked(f,i=i):
                    self.nav_checks.pop(i,None)
                    try:self.nav_states[i]=f.result().current_state.id==3
                    except Exception:pass
                future.add_done_callback(checked)
            for i,(future,since) in list(self.nav_checks.items()):
                if wall-since>5.:
                    future.cancel();self.nav_checks.pop(i,None)
        now=self.get_clock().now().nanoseconds/1e9
        dt=0. if self.last_time is None else max(0.,min(1.,now-self.last_time));self.last_time=now
        if self.perception and now-self.perception_at>=3.:
            self.perception_at=now
            if self.perception.update(self.engine.robots):self.publish_map()
        start_problem=''
        if self.pair and self.pair.fault:
            start_problem = self.pair.fault
        elif not self.started:
            if self.manual_start:
                if self.pair:
                    start_problem = self.pair_problem()
                    if start_problem and start_problem != self.last_prepare_problem:
                        self.get_logger().info(start_problem)
                    self.last_prepare_problem = start_problem
                    ready = not start_problem
                elif self.preparation is None:
                    ready=self.fleet_ready()
                    if ready and self.search.gate:
                        start_problem = self.search.gate.start_problem()
                        if start_problem and start_problem != self.last_prepare_problem:
                            self.get_logger().info(start_problem)
                        self.last_prepare_problem = start_problem
                        ready = not start_problem
                else:
                    fleet_problem=self.mixed_start_problem()
                    self.preparation.check(wall,fleet_problem)
                    start_problem=fleet_problem or self.preparation.path_problem()
                    ready=not start_problem
                    if start_problem and start_problem!=self.last_prepare_problem:
                        self.get_logger().info(start_problem,throttle_duration_sec=2.)
                    self.last_prepare_problem=start_problem
                phase='WAITING_FOR_START' if ready else 'PREPARING'
                if phase!=self.engine.phase and phase=='WAITING_FOR_START':
                    self.get_logger().info('2단계 준비 완료. /disaster/phase2/start 호출 대기 중입니다.')
                self.engine.phase=phase
            elif self.fleet_ready():
                self.begin_mission()
        if self.started and self.engine.phase=='RUNNING':
            if self.pair and (self.fresh()!=Status.SUCCESS or self.pair.fault):
                self.halt_pair(self.pair.fault or '가상 위치·센서 갱신 중단')
            elif self.fresh()==Status.SUCCESS:
                self.engine.advance(dt);self.team.tick()
                if self.course and self.search.gate and self.search.gate.phase == 'blocked':
                    if self.pair:
                        self.halt_pair(self.search.gate.blocker)
                    else:
                        self.engine.phase = 'GATE_STOPPED'
                        for i in range(len(self.engine.robots)):
                            self.engine.assign(i, 'idle')
                if self.passing and self.search.gate.phase == 'done':
                    self.passing.tick()
                for tree in self.robot_trees:tree.tick()
            else:
                if self.course:
                    for i in range(len(self.engine.robots)):
                        self.engine.assign(i,'idle')
                        self.execute(i)
                for pub in self.stops:pub.publish(Twist())
        elif self.started:
            for i in range(len(self.cfg["starts"])):
                self.engine.assign(i,'idle');self.robot_trees[i].tick();self.stops[i].publish(Twist())
        if now-self.pub_at<.5:return
        self.pub_at=now;obs=self.engine.observe();obs['team_bt']=self.team.snapshot()
        obs['readiness']=dict(nav_active=self.nav_states,pose_age_s=time.monotonic()-self.last_pose,
                              action_servers=[self.nav_ready(i) for i in range(len(self.nav_clients))])
        if self.course:
            if self.search.gate:
                obs['readiness']['start_blocker'] = start_problem
                obs['gate'] = self.search.gate.status()
                if self.passing:
                    obs['crossing_pairs'] = sorted(self.passing.approaching)
                    obs['following_plan'] = [i for i in self.passing.routes if self.passing.route(i)]
                if self.passing and self.passing.active:
                    obs['passing'] = self.passing.active
            obs['readiness']['scan_age_s']=[round(time.monotonic()-t,3) if math.isfinite(t) else None for t in self.sensors.last]
            obs['readiness']['scan_pending']=[len(q) for q in self.sensors.pending]
            if self.pair:
                obs['readiness'].update(prepared_pose=self.cfg['phase2_prepared_pose'],
                    start_blocker=start_problem, paired=dict(state=self.pair.state,
                    command_id=self.pair.version, fault=self.pair.fault,
                    waiting=self.engine.waiting_for_pair(self.engine.robots[0])))
            if self.preparation is not None:
                pose_problem=self.sensors.real_pose_problem
                obs['readiness'].update(
                    prepared_pose=self.preparation.pose, exit_waypoint=self.preparation.target,
                    exit_path_ready=self.preparation.checked, start_blocker=start_problem,
                    real_localization=dict(
                        state='waiting_for_tf' if pose_problem else 'live_tf', reason=pose_problem))
            for r in self.engine.robots:
                i=r['id']
                identity='실제' if self.course_real and i==0 else '가상'
                activity=self.search.activity(r)
                if self.passing and self.passing.temporary(i):
                    activity=f"리모{self.passing.active['other']+1}에 통로 양보 중"
                if self.started and self.engine.phase=='RUNNING' and self.fresh()!=Status.SUCCESS:
                    activity='센서·위치 갱신 대기'
                obs['robots'][i].update(identity=identity,activity=activity)
                if self.last_activities.get(i)!=activity:
                    self.get_logger().info(f"[리모 {i+1} · {identity}] {activity}")
                    self.last_activities[i]=activity
        if self.physical:obs['physical_status']={**self.physical.link.status,'fault':self.physical.fault,'world_bounds':self.physical.config['physical_bounds']}
        obs['robot_bts']=[t.snapshot() for t in self.robot_trees]
        if hasattr(self.policy,'tree'):
            obs['allocation_bt']=self.policy.tree.snapshot()
            obs['region_owners']=self.policy.owners
        self.publisher.publish(String(data=json.dumps(obs)))
        (ROOT/'runtime/latest.json').write_text(json.dumps(obs,indent=2))
        if self.engine.phase in ('COMPLETE','TIME_LIMIT','BATTERY_FAILURE'):
            if self.course and not self.course_saved:
                import yaml
                path=self.grid.source_path.with_name('observed.pgm')
                self.grid.image.save(path)
                meta=yaml.safe_load(self.grid.source_path.with_suffix('.yaml').read_text())
                meta['image']=path.name
                path.with_suffix('.yaml').write_text(yaml.safe_dump(meta))
                self.course_saved=True
            (ROOT/'runtime/result.json').write_text(json.dumps(dict(backend='webots',
                phase=self.engine.phase,time_s=self.engine.time,completed=sum(j['state']=='done' for j in self.engine.jobs.values()),
                total=len(self.cfg['tasks']),surveyed=len(self.engine.surveyed),survey_excluded=len(self.engine.survey_excluded),survey_total=len(self.cfg['survey']),seed=self.cfg.get('seed'),robots=len(self.cfg['starts']),
                policy=self.engine.policy_name,model=getattr(self.policy,'model_path',None),
                model_sha256=getattr(self.policy,'model_sha256',None),
                fire_growth_per_s=self.cfg.get('fire_growth_per_s',0.)),indent=2))
        if self.event_index<len(self.engine.events):
            with (ROOT/'runtime/events.jsonl').open('a') as f:
                for e in self.engine.events[self.event_index:]:f.write(json.dumps(e)+'\n')
            self.event_index=len(self.engine.events)
        markers=MarkerArray()
        if self.physical:
            m=Marker();m.header.frame_id='map';m.ns='physical_region';m.id=0;m.type=Marker.LINE_STRIP;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.06;m.color.g=.8;m.color.b=.5;m.color.a=1.
            a,b,c,d=self.physical.config['physical_bounds'];m.points=[Point(x=float(x),y=float(y),z=.04) for x,y in [(a,b),(c,b),(c,d),(a,d),(a,b)]];markers.markers.append(m)
        for r in obs['robots']:
            m=Marker();m.header.frame_id='map';m.ns='robots';m.id=r['id'];m.type=Marker.ARROW;m.action=Marker.ADD
            xy,yaw=self.replica_pose if self.course_real and r['id']==0 else (r['xy'],r['yaw'])
            m.pose.position.x=float(xy[0]);m.pose.position.y=float(xy[1]);m.pose.position.z=.2
            m.pose.orientation.z=math.sin(yaw/2);m.pose.orientation.w=math.cos(yaw/2)
            m.scale.x=.6;m.scale.y=.25;m.scale.z=.2;m.color.a=1.
            m.color.r,m.color.g,m.color.b=COLORS[r['id']] if self.course else (.3,.65,.9)
            markers.markers.append(m)
        for key,j in obs['tasks'].items():
            m=Marker();m.header.frame_id='map';m.ns='tasks';m.id=int(key);m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD
            if self.course and j['state']=='done':
                m.action=Marker.DELETE
                markers.markers.append(m)
                continue
            m.pose.position.x=float(j['xy'][0]);m.pose.position.y=float(j['xy'][1]);m.pose.position.z=.8;m.pose.orientation.w=1.
            m.scale.z=.4;m.color.r=.2;m.color.g=.6;m.color.b=.2;m.color.a=1.
            crew=j['working']
            if self.course:
                crew=j['arrived']
            m.text=f"{j['kind']} {100*j['progress_s']/j['seconds']:.0f}% ({crew}/{j['minimum']})"
            if j.get('escalated') and j['state']=='paused':
                m.text += ' SUPPORT NEEDED'
                m.color.r,m.color.g,m.color.b=1.,.4,.15
            markers.markers.append(m)
        for key,j in obs['tasks'].items():
            radius=j.get('work_zone_radius')
            if radius is None:continue
            m=Marker();m.header.frame_id='map';m.ns='work_areas';m.id=int(key);m.type=Marker.LINE_LIST
            if self.course and j['state']=='done':
                m.action=Marker.DELETE
                markers.markers.append(m)
                continue
            m.pose.orientation.w=1.;m.scale.x=.035;m.color.r=.65;m.color.g=.45;m.color.b=.2;m.color.a=.6
            for cx,cy in j['work_positions']:
                for k in range(32):
                    for angle in (k*math.tau/32,(k+1)*math.tau/32):
                        m.points.append(Point(x=cx+radius*math.cos(angle),y=cy+radius*math.sin(angle),z=.06))
            markers.markers.append(m)
        for z in obs.get('regions',[]):
            x0,y0,x1,y1=z['bounds']
            m=Marker();m.header.frame_id='map';m.ns='regions';m.id=z['id'];m.type=Marker.LINE_STRIP
            m.pose.orientation.w=1.;m.scale.x=.035;m.color.r=.35;m.color.g=.45;m.color.b=.55;m.color.a=.6
            m.points=[Point(x=float(x),y=float(y),z=.03) for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1),(x0,y0))]
            markers.markers.append(m)
            label=Marker();label.header.frame_id='map';label.ns='region_labels';label.id=z['id'];label.type=Marker.TEXT_VIEW_FACING
            label.pose.position.x=(x0+x1)/2;label.pose.position.y=y1-.5;label.pose.position.z=.15;label.pose.orientation.w=1.
            label.scale.z=.45;label.color.r=.2;label.color.g=.35;label.color.b=.4;label.color.a=1.
            label.text=f"{z['name']} {z['visited']}/{z['total']}"+(f" (blocked {z['excluded']})" if z.get('excluded') else '');markers.markers.append(label)
        for visited in (False,True):
            m=Marker();m.header.frame_id='map';m.ns='inspection_points';m.id=int(visited);m.type=Marker.SPHERE_LIST
            m.pose.orientation.w=1.;m.scale.x=m.scale.y=.2;m.scale.z=.05;m.color.a=.7
            m.color.r,m.color.g,m.color.b=(.2,.6,.35) if visited else (.5,.5,.5)
            m.points=[Point(x=float(p[0]),y=float(p[1]),z=.05) for i,p in enumerate(obs['survey']) if (i in obs['surveyed'])==visited]
            markers.markers.append(m)
        for r in obs['robots']:
            m=Marker();m.header.frame_id='map';m.ns='goals';m.id=r['id'];m.type=Marker.SPHERE
            m.pose.orientation.w=1.;m.scale.x=m.scale.y=.35;m.scale.z=.1;m.color.a=1.
            m.color.r,m.color.g,m.color.b=(.2,.55,.8) if r['role']=='survey' else (.9,.5,.15)
            if r['target']:
                m.pose.position.x=float(r['target'][0]);m.pose.position.y=float(r['target'][1]);m.pose.position.z=.1
            else:m.action=Marker.DELETE
            markers.markers.append(m)
        self.markers.publish(markers)


def main():
    rclpy.init();node=Runtime()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node.pair:
            node.pair.close()
        if node.preparation is not None and rclpy.ok():
            node.preparation.cancel_check()
        if node.course and rclpy.ok():
            for handle in node.handles.values():handle.cancel_goal_async()
        if node.physical:node.physical.close()
        if rclpy.ok():
            for pub in node.stops:pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
