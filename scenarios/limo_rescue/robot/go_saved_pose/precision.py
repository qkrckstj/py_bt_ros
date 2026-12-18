"""Short forward-only docking using exterior lidar, map TF and odometry."""
import math
import time
from pathlib import Path
import numpy as np

XY = .015
YAW = math.radians(2.0)
WORK_TOLERANCE = (.02, math.radians(5.0))
OFFSET = .12
LIMIT = .21
MAX_V = .035
MAX_W = .14


def wrap(x):
    return math.remainder(x, math.tau)


def staging(goal):
    h = math.radians(goal['yaw_deg'])
    return dict(goal, x=goal['x']-OFFSET*math.cos(h), y=goal['y']-OFFSET*math.sin(h))


def direction(h):
    return np.array([math.cos(h), math.sin(h)])


def scan_points(msg):
    ranges = np.asarray(msg.ranges)
    angles = msg.angle_min + np.arange(len(ranges))*msg.angle_increment
    valid = np.isfinite(ranges) & (ranges > 0) & (ranges <= msg.range_max)
    if valid.sum() < 40 or (valid & (np.abs(angles) < .45)).sum() < 8:
        raise RuntimeError('라이다 전방 측정 부족')
    return np.column_stack((.103+ranges[valid]*np.cos(angles[valid]),
                            ranges[valid]*np.sin(angles[valid])))


class CornerMismatch(RuntimeError):
    """One rejected fit between the candle reference and map pose."""


def check_corner_fit(residual, shift, yaw, step):
    values = (residual, shift, yaw, step)
    if not all(map(math.isfinite, values)):
        raise RuntimeError('초 2번 외벽 정합 수치 오류')
    reasons = []
    if residual > .014:
        reasons.append(f'잔차 {residual*1000:.2f}mm > 14mm')
    if shift > .065:
        reasons.append(f'위치 차이 {shift*100:.3f}cm > 6.5cm')
    if yaw > .14:
        reasons.append(f'방향 차이 {math.degrees(yaw):.3f}° > {math.degrees(.14):.3f}°')
    if step > .004:
        reasons.append(f'마지막 보정량 {step:.6f} > 0.004')
    if reasons:
        raise CornerMismatch('초 2번 외벽과 지도 자세 불일치 | ' + ', '.join(reasons))


CANDLE_FAULT_SECONDS = 10.0


def pose_jump(dt, old, new):
    """Return the original threshold violations, always relative to a trusted pose."""
    ds = math.dist(new[:2],old[:2])
    da = abs(wrap(new[2]-old[2]))
    reasons = []
    if dt > .25:
        reasons.append(f'주기 {dt:.3f}s > 0.25s')
    if ds > .035:
        reasons.append(f'위치 {ds*100:.2f}cm > 3.5cm')
    if da > .10:
        reasons.append(f'방향 {math.degrees(da):.2f}° > {math.degrees(.10):.2f}°')
    if reasons:
        return '위치 추정 변화 과다 | ' + ', '.join(reasons)
    return None


def wheel_pose(odom):
    p = odom.pose.pose
    q = p.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    pos = (p.position.x, p.position.y, yaw)
    if not (.98 <= math.hypot(q.x,q.y,q.z,q.w) <= 1.02 and all(map(math.isfinite,pos))):
        raise RuntimeError('정밀 제어 오도메트리 수치 오류')
    return pos


def advance_pose(base, start, end):
    """Apply the measured odometry displacement in the map frame."""
    dx,dy = end[0]-start[0], end[1]-start[1]
    angle = base[2]-start[2]
    c,s = math.cos(angle), math.sin(angle)
    return (base[0]+c*dx-s*dy, base[1]+s*dx+c*dy, wrap(angle+end[2]))


class CandleTrack:
    """Reject a noisy fit, not a control cycle. Never reuse a velocity command."""
    def __init__(self):
        self.bad_since = None
        self.last_bad_scan = -1
        self.wheels = None
        self.has_fit = False

    def update(self, tick, stamp, raw, fit, reason, previous, wheels):
        # raw was independently checked against the map perimeter by Exterior.
        fallback = raw
        if previous is not None and self.wheels is not None:
            then, old = previous
            if reason is None:
                reason = pose_jump(tick-then, old if self.has_fit else fit, fit)
            if reason is not None or self.bad_since is not None:
                if pose_jump(0., self.wheels, wheels):
                    raise RuntimeError('정밀 제어 오도메트리 불연속')
                fallback = advance_pose(old, self.wheels, wheels)
        self.wheels = wheels
        if reason is not None:
            self.last_bad_scan = max(self.last_bad_scan, stamp)
            if self.bad_since is None:
                self.bad_since = tick
                print(f'초 2번 오도메트리 보정 중 | {reason}', flush=True)
        elif self.bad_since is None or stamp > self.last_bad_scan:
            self.has_fit = True
            self.bad_since = None
            return fit
        if tick-self.bad_since >= CANDLE_FAULT_SECONDS:
            raise RuntimeError(f'초 2번 10초 연속 이상 | {reason or "새 스캔 대기"}')
        return fallback


def corner_pose(goal, pose, points, reference):
    """Fit a fixed outer corner, using only returns near its reference contour."""
    from scipy.spatial import cKDTree
    origin = np.array([goal['x'],goal['y']])
    yaw = math.radians(goal['yaw_deg'])
    def rot(a):
        c,s=math.cos(a),math.sin(a)
        return np.array([[c,s],[-s,c]])
    initial=(np.array(pose[:2])-origin)@rot(-yaw)
    heading=wrap(pose[2]-yaw)
    xy=initial.copy()
    angle=heading
    mid=reference[4:-4]
    tangent=reference[8:]-reference[:-8]
    normals=tangent[:,::-1]*[1,-1]
    normals/=np.linalg.norm(normals,axis=1)[:,None]
    tree=cKDTree(mid)
    for i in range(10):
        rotated=points@rot(angle)
        d,idx=tree.query(rotated+xy)
        ok=d<(.085 if i<3 else .045)
        n=normals[idx[ok]]
        p=rotated[ok]
        if len(p)<55:
            raise RuntimeError('초 2번 외벽 모서리 관측 부족')
        residual=((p+xy-mid[idx[ok]])*n).sum(axis=1)
        A=np.c_[n,p[:,0]*n[:,1]-p[:,1]*n[:,0]]
        weight=1/np.sqrt(1+(residual/.015)**2)
        if np.linalg.cond(A)>15:
            raise RuntimeError('외벽 모서리 방향 구분 불가')
        step=np.linalg.lstsq(A*weight[:,None],-residual*weight,rcond=None)[0]
        xy+=step[:2]
        angle+=step[2]
    check_corner_fit(np.median(abs(residual)), np.linalg.norm(xy-initial),
                     abs(angle-heading), np.linalg.norm(step))
    return (*(origin+xy@rot(yaw)),wrap(yaw+angle))


def wall_pose(goal, pose, points):
    """Project cross-track error onto the surveyed wall. Keep TF along the wall."""
    ref = goal.get('right_outer_wall')
    if not ref:
        return pose
    x,y,h = pose
    angle = math.radians(goal['yaw_deg']+ref['line_angle_from_base_forward_deg'])
    normal = direction(angle-math.pi/2)
    dist = float((np.array(ref['nearest_point_map_m'])-[x,y]) @ normal)
    theta = angle-h
    tangent = direction(theta)
    side = direction(theta-math.pi/2)
    # Only use the part of the fixed outer wall near the saved patch.
    proj = points @ tangent
    subset = points[(abs(points @ side-dist)<.055) & (proj>-.12) & (proj<.34)]
    if len(subset)<14:
        raise RuntimeError('인형 작업 위치 오른쪽 외벽 관측 부족')
    for _ in range(3):
        c = subset.mean(axis=0)
        axis = np.linalg.svd(subset-c,full_matrices=False)[2][0]
        if axis @ tangent < 0:
            axis = -axis
        n = np.array([axis[1],-axis[0]])
        subset = subset[abs((subset-c) @ n)<.012]
        if len(subset)<12 or np.ptp(subset @ axis)<.14:
            raise RuntimeError('외벽 직선 구간 부족')
    correction = dist - float(c @ n)
    dh = wrap(theta-math.atan2(axis[1],axis[0]))
    if abs(correction)>.045 or abs(dh)>math.radians(8):
        raise RuntimeError('외벽과 지도 불일치')
    return x+correction*normal[0], y+correction*normal[1], wrap(h+dh)


def errors(goal, pose):
    x,y,h = pose
    dx,dy = goal['x']-x, goal['y']-y
    e = math.hypot(dx,dy), wrap(math.atan2(dy,dx)-h), wrap(math.radians(goal['yaw_deg'])-h)
    if not all(map(math.isfinite,e)):
        raise RuntimeError('invalid pose')
    return e


def control(e, tolerance=(XY,YAW)):
    xy,yaw_limit = tolerance
    d,bearing,yaw = e
    if d>LIMIT:
        raise RuntimeError('정밀 제어 범위 초과')
    if d<=xy and abs(yaw)<=yaw_limit:
        return 0.,0.
    angle = yaw if d<=xy else bearing
    if d>xy and abs(angle)>math.radians(110):
        raise RuntimeError('목표가 차체 뒤에 있음. 자동 후진 중단')
    w = math.copysign(min(MAX_W,max(.045,1.4*abs(angle))),angle) if abs(angle)>.016 else 0.
    v = min(MAX_V,max(.016,.6*d)) if d>xy and abs(angle)<.15 else 0.
    return v,w


class ClearanceBlocked(RuntimeError):
    """The footprint clearance check prevented further base movement."""


def clear(points, v, w):
    # Sweep the padded 32 x 22 cm footprint, including a braking margin.
    for dt in (0.,.25,.5,.75,1.):
        angle = w*dt
        x,y = (points-[v*dt,0.]).T
        f = x*math.cos(angle)+y*math.sin(angle)
        s = -x*math.sin(angle)+y*math.cos(angle)
        if np.any((abs(f)<.18) & (abs(s)<.13)):
            raise ClearanceBlocked('정밀 이동 공간 부족')


def reference(goal):
    ref = None
    if 'exterior_scan' in goal:
        ref=np.loadtxt(Path(__file__).with_name(goal['exterior_scan']),delimiter=',')
    return ref


def refine(goal, pose, points, ref):
    if ref is not None:
        return corner_pose(goal,pose,points,ref)
    return wall_pose(goal,pose,points)


class PoseUnavailable(RuntimeError):
    """Transient pose or sensor gap during navigation or alignment."""


def align(node, goal, read_pose, read_scan, read_odom, now, exterior=None, *, guard=False, heading_only=False,
          recover=None, tolerance=(XY,YAW), wall_current=None):
    import rclpy
    from geometry_msgs.msg import Twist
    ref = reference(goal)
    tracker = CandleTrack() if ref is not None else None
    final_heading = False
    deadline = time.monotonic()+8
    while node.count_publishers('/cmd_vel'):
        if time.monotonic()>deadline:
            raise RuntimeError('다른 /cmd_vel 발행기가 있어 정밀 제어 중단')
        rclpy.spin_once(node,timeout_sec=.05)
    pub = node.create_publisher(Twist,'/cmd_vel',1)
    started = time.monotonic()
    stable = None
    previous = None
    travel = rotation = 0.
    report = started
    last_cmd = (0.,0.)
    try:
        while True:
            tick = time.monotonic()
            if tick-started>45:
                raise RuntimeError('정밀 제어 시간 초과')
            until = tick+.05
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.005)
            msg,odom = read_scan(),read_odom()
            if not pub.get_subscription_count() or not msg or not odom:
                if tick-started<2 and previous is None:
                    continue
                raise RuntimeError('차체 또는 센서 연결 없음')
            if node.count_publishers('/cmd_vel')!=1:
                raise RuntimeError('주행 명령 충돌')
            try:
                for data in (msg,odom):
                    stamp = data.header.stamp
                    if not -.05<=now()-stamp.sec-stamp.nanosec*1e-9<.30:
                        raise PoseUnavailable('센서 갱신 중단')
                points = scan_points(msg)
                pose = read_pose()
            except PoseUnavailable as exc:
                if recover is None:
                    raise
                for _ in range(4):
                    pub.publish(Twist())
                    time.sleep(.03)
                stable = None
                last_cmd = (0.,0.)
                pause = time.monotonic()
                recover(exc)
                # Only exclude stationary recovery time. Retain travel and turn limits.
                resumed = time.monotonic()
                started += resumed-pause
                if tracker is not None:
                    # Independent sensor recovery re-establishes the odom anchor.
                    tracker = CandleTrack()
                    final_heading = False
                    previous = None
                elif previous is not None:
                    previous = resumed, previous[1]
                continue
            if exterior:
                exterior.check(pose,points)
            raw = pose
            rejected = None
            scan_ns = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
            try:
                pose = refine(goal,pose,points,ref)
            except CornerMismatch as exc:
                rejected = str(exc)
                pose = None
            vel = odom.twist.twist
            speed = math.hypot(vel.linear.x,vel.linear.y)
            rate = abs(vel.angular.z)
            if not (speed<.09 and rate<.38):
                raise RuntimeError('예상 밖 차체 속도')
            if previous is not None:
                t0,old = previous
                dt = tick-t0
                travel += speed*dt
                rotation += rate*dt
                if travel>.255 or rotation>4.0:
                    raise RuntimeError(f'정밀 이동 한도 초과 | 누적 {travel*100:.2f}cm, {rotation:.3f}rad')
                if tracker is None and pose is not None:
                    rejected = pose_jump(dt,old,pose)
            if tracker is not None:
                pose = tracker.update(tick,scan_ns,raw,pose,rejected,previous,wheel_pose(odom))
            elif rejected is not None:
                raise RuntimeError(rejected)
            previous=tick,pose
            e = errors(goal,pose)
            if heading_only:
                if e[0] > .05:
                    raise RuntimeError('출발선 위치 오차 5cm 초과')
                v,w = control((0.,0.,e[2]))
            elif tracker is not None:
                # Drive to 1.5 cm, then use the configured arrival tolerance while turning and settling.
                approach_xy = min(.015, tolerance[0])
                if e[0] <= approach_xy:
                    final_heading = True
                elif e[0] > tolerance[0]:
                    final_heading = False
                xy = tolerance[0] if final_heading else approach_xy
                v,w = control(e, (xy, tolerance[1]))
            else:
                v,w = control(e,tolerance)
            if tick>=report:
                print(f'정밀 보정 {e[0]*100:.2f}cm, {math.degrees(e[2]):+.2f}°',flush=True)
                report=tick+1
            if v or w:
                stable=None
                v=min(v,last_cmd[0]+.004)
                w=max(last_cmd[1]-.02,min(last_cmd[1]+.02,w))
                if guard:
                    clear(points,v,w)
            elif speed<.006 and rate<.02:
                if stable is None:
                    stable=tick
                if (tick-stable>=1.0 and (tracker is None or tracker.bad_since is None)
                        and (wall_current is None or wall_current())):
                    print(f'정밀 정지 확인 {e[0]*100:.2f}cm, {math.degrees(e[2]):+.2f}°',flush=True)
                    return
            else:
                stable=None
            cmd=Twist()
            cmd.linear.x=float(v)
            cmd.angular.z=float(w)
            pub.publish(cmd)
            last_cmd=v,w
    finally:
        for _ in range(4):
            pub.publish(Twist())
            time.sleep(.03)
        node.destroy_publisher(pub)

class Exterior:
    """Check that current localization is supported by the mapped perimeter."""
    def __init__(self, folder, digest):
        import hashlib
        import yaml
        from scipy.spatial import cKDTree
        raw=(folder/'map.pgm').read_bytes()
        meta=yaml.safe_load((folder/'map.yaml').read_text())
        if (hashlib.sha256(raw).hexdigest()!=digest or meta['resolution']!=.05
                or meta['origin']!=[-3.32,-1.82,0.]):
            raise RuntimeError('저장된 외벽 기준과 지도 불일치')
        image=np.frombuffer(raw[-142*184:],dtype=np.uint8).reshape(184,142)[::-1]
        j,i=np.where(image==0)
        x,y=i*.05-3.295,j*.05-1.795
        mask=((y<.46)&(x>.15)&(y<.36*x-.4))|((x>1.96)&(y<3.4)&(x>2.63-.24*y))
        mask &= ~((y>.5)&(y<1.8)&(x<2.37))
        self.tree=cKDTree(np.column_stack([x[mask],y[mask]]))

    def check(self,pose,points):
        x,y,h=pose
        c,s=math.cos(h),math.sin(h)
        world=points @ [[c,s],[-s,c]]+[x,y]
        distances,_=self.tree.query(world)
        good=world[distances<.08]
        if len(good)<14 or np.linalg.norm(np.ptp(good,axis=0))<.16:
            raise RuntimeError('외곽벽 실측 부족. 정밀 제어 중단')
