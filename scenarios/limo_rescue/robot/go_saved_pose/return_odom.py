"""Doll departure. Only relative wheel odometry drives the two consecutive motions."""
import math
import time

BACK = .20
LEFT = math.radians(150)
MAX_V = .32
MAX_W = .30


def wrap(h):
    return math.remainder(h, math.tau)


def check_clearance(points, v, w):
    import precision
    if v < 0 and w == 0:
        # Swept rectangle for straight retreat. Keep the 2 cm side and rear
        # margins. Only the receding front edge has a 1 cm stand-off.
        x,y = points.T
        if ((x >= v-.18) & (x <= .17) & (abs(y) <= .13)).any():
            raise precision.ClearanceBlocked('인형 작업 후 후진 공간 부족')
    else:
        precision.clear(points,v,w)


def observation(msg, now):
    if msg is None or msg.header.frame_id!='odom' or msg.child_frame_id!='base_link':
        raise RuntimeError('복귀 오도메트리 좌표계 불일치')
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    p = msg.pose.pose
    q = p.orientation
    t = msg.twist.twist
    if not -.05 <= now-stamp < .30:
        raise RuntimeError('복귀 오도메트리 갱신 지연')
    if not .98 <= math.hypot(q.x,q.y,q.z,q.w) <= 1.02:
        raise RuntimeError('복귀 오도메트리 방향 오류')
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    if not (math.hypot(t.linear.x,t.linear.y) < .42 and abs(t.angular.z) < .48):
        raise RuntimeError('복귀 차체 속도 이상')
    return stamp, (p.position.x,p.position.y,yaw)


class Departure:
    def __init__(self, origin, tick):
        self.origin = self.previous = origin
        self.started = self.tick = self.progress_at = tick
        self.best = self.v = self.w = 0.
        self.turning = False

    def displacement(self, pose):
        a,b,h = self.origin
        x,y = pose[0]-a, pose[1]-b
        return (-x*math.cos(h)-y*math.sin(h), y*math.cos(h)-x*math.sin(h),
                wrap(pose[2]-h))

    def step(self, pose, tick):
        dt = tick-self.tick
        if not 0 <= dt < .25 or tick-self.started > 19:
            raise RuntimeError('복귀 이탈 제어 시간 초과')
        if (not all(map(math.isfinite,pose)) or math.dist(pose[:2], self.previous[:2])>.10
                or abs(wrap(pose[2]-self.previous[2]))>.13):
            raise RuntimeError('복귀 오도메트리 불연속')
        self.tick, self.previous = tick, pose
        back, side, angle = self.displacement(pose)
        if (not -.02 <= back <= BACK+.04 or abs(side)>.05 or
                not -.10 <= angle <= LEFT+.08 or (not self.turning and abs(angle)>.12)):
            raise RuntimeError('복귀 이탈 경로 편차 초과')
        if not self.turning and back >= BACK-.006:
            self.turning = True
            self.progress_at, self.best = tick, angle
        progress = angle if self.turning else back
        if progress > self.best + .003:
            self.best, self.progress_at = progress, tick
        if tick-self.progress_at>1.7:
            raise RuntimeError('복귀 이탈 중 차체 움직임 없음')
        # Brake as the remaining distance decreases. No timed dwell between phases.
        if not self.turning:
            self.v = min(MAX_V, self.v + .8*min(dt,.05), max(.035, 3.8*(BACK-back)))
            return -self.v, 0.
        if angle >= LEFT-math.radians(.8):
            return None
        self.w = min(MAX_W, self.w + .65*min(dt,.05), max(.06, 2.4*(LEFT-angle)))
        return 0., self.w

    def verify(self, pose):
        back, side, angle = self.displacement(pose)
        print(f'복귀 이탈 실측 후진 {back*100:.1f}cm, 좌회전 {math.degrees(angle):.1f}°',flush=True)
        if not (abs(back-BACK)<=.035 and abs(side)<=.05 and abs(wrap(angle-LEFT))<=math.radians(3)):
            raise RuntimeError('후진 또는 좌회전 최종 오차 초과')


def depart(node, read_odom, now, check_motion, connected):
    import rclpy
    from geometry_msgs.msg import Twist
    if node.count_publishers('/cmd_vel'):
        raise RuntimeError('다른 주행 발행기 감지')
    pub = node.create_publisher(Twist,'/cmd_vel',1)
    plan = None
    deadline = time.monotonic()+2
    try:
        while True:
            until = time.monotonic()+.03
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.005)
            if not connected():
                raise RuntimeError('복귀 BT 연결 종료')
            if not pub.get_subscription_count() or node.count_publishers('/cmd_vel')!=1:
                if plan is None and time.monotonic()<deadline:
                    continue
                raise RuntimeError('복귀 주행 명령 연결 또는 발행기 충돌')
            msg = read_odom()
            stamp, pose = observation(msg, now())
            tick = time.monotonic()
            if plan is None:
                t = msg.twist.twist
                if math.hypot(t.linear.x,t.linear.y)>=.01 or abs(t.angular.z)>=.03:
                    raise RuntimeError('복귀 이탈 전 정지 확인 실패')
                print('오도메트리 후진 20cm (최대 0.32m/s) → 좌회전 150° (최대 0.30rad/s)',flush=True)
                plan = Departure(pose, tick)
                last_stamp = stamp
                continue
            elif not 0 <= stamp-last_stamp < .30:
                raise RuntimeError('복귀 오도메트리 시간 불연속')
            last_stamp = stamp
            speeds = plan.step(pose, tick)
            if speeds is None:
                return plan
            if speeds[0]<0 and abs(msg.twist.twist.angular.z)>.10:
                raise RuntimeError('직선 후진 중 예상 밖 회전')
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = speeds
            check_motion(cmd)
            pub.publish(cmd)
    finally:
        try:
            for _ in range(4):
                pub.publish(Twist())
                time.sleep(.025)
        finally:
            node.destroy_publisher(pub)
