"""Only an accepted, foreground door action may feed the LIMO base."""
from contextlib import contextmanager
import math
import time

OUTPUT = '/door_nav/velocity'


def check_source(node):
    sources = node.get_publishers_info_by_topic(OUTPUT)
    if not sources or any(ep.node_namespace != '/door_nav2' or ep.node_name not in
                          ('behavior_server','controller_server') for ep in sources):
        raise RuntimeError('문 주행 속도 발행기 확인 실패')


@contextmanager
def bridge(node, active):
    from geometry_msgs.msg import Twist
    check_source(node)
    if node.count_publishers('/cmd_vel'):
        raise RuntimeError('다른 차체 주행 명령 감지')
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    sub = None
    def forward(msg):
        if not active():
            return
        if node.count_publishers('/cmd_vel') != 1:
            raise RuntimeError('차체 주행 명령 충돌')
        check_source(node)
        if not all(map(math.isfinite,(msg.linear.x,msg.linear.y,msg.angular.z))):
            raise RuntimeError('Nav2 속도 오류')
        pub.publish(msg)
    try:
        sub = node.create_subscription(Twist,OUTPUT,forward,1)
        yield
    finally:
        if sub is not None:
            node.destroy_subscription(sub)
        try:
            for _ in range(3):
                pub.publish(Twist())
                time.sleep(.03)
        finally:
            node.destroy_publisher(pub)
