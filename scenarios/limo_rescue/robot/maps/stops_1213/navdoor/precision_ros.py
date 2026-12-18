import time,math
import numpy as np
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import BackUp,DriveOnHeading,Spin
from rclpy.action import ActionClient
from precision import match

class Precision:
    def setup_alignment(self):
        self.fine={name:ActionClient(self.node,kind,'/'+name) for name,kind in
                   [('backup',BackUp),('drive_on_heading',DriveOnHeading),('spin',Spin)]}
        self.scans=[]
        self.stopped=None
        self.node.create_subscription(Odometry,'/odom',self.odometry,qos_profile_sensor_data)
        self.node.create_subscription(LaserScan,'/scan',self.capture,qos_profile_sensor_data)

    def age(self,msg):
        s=msg.header.stamp
        return self.node.get_clock().now().nanoseconds/1e9-s.sec-s.nanosec/1e9

    def odometry(self,msg):
        v=msg.twist.twist
        if abs(v.linear.x)<.005 and abs(v.angular.z)<.012 and -.05<self.age(msg)<.3:
            self.stopped=time.monotonic()
        else:
            self.stopped=None
            self.scans.clear()

    def capture(self,msg):
        if msg.header.frame_id!='laser_link' or self.stopped is None or time.monotonic()-self.stopped>.25:return
        if not -.05<self.age(msg)<.45:return
        stamp=msg.header.stamp
        if self.scans and self.scans[-1].header.stamp==stamp:return
        self.scans.append(msg)
        self.scans=self.scans[-9:]

    async def door_samples(self):
        await self.pause(.5)
        self.scans=[]
        deadline=time.monotonic()+6
        while len(self.scans)<9 and time.monotonic()<deadline:await self.pause(.1)
        frames=list(self.scans)
        if len(frames)!=9 or self.age(frames[-1])>.45 or self.age(frames[0])>1.6:return []
        m=frames[-1]
        a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment
        batch=[match(np.median([s.ranges for s in frames[i:i+3]],axis=0),a) for i in (0,3,6)]
        if np.any(np.ptp(batch,axis=0)>[.008,.008,.015]):return []
        return batch

    async def adjust(self,kind,value):
        if self.stopped is None or time.monotonic()-self.stopped>.25:return False
        if kind=='spin':
            key='spin';g=Spin.Goal();g.target_yaw=float(value)
        else:
            key='backup' if value<0 else 'drive_on_heading'
            g=BackUp.Goal() if value<0 else DriveOnHeading.Goal()
            g.target.x=float(value);g.speed=.025
        g.time_allowance.sec=6
        client=self.fine[key]
        if not client.wait_for_server(timeout_sec=6):return False
        return await self.fine_action(client,g)

class Local(Precision):
    def __init__(self,node):
        self.node=node
        self.setup_alignment()
    def report(self,msg):print(msg,flush=True)
    async def pause(self,duration):
        import rclpy
        end=time.monotonic()+duration
        while time.monotonic()<end:rclpy.spin_once(self.node,timeout_sec=.02)
    async def fine_action(self,client,g):
        h=self.wait(client.send_goal_async(g),5)
        if not h.accepted:return False
        try:return self.wait(h.get_result_async(),9).status==4
        except BaseException:
            self.wait(h.cancel_goal_async(),4)
            raise

if __name__=='__main__':
    import rclpy,asyncio
    from precision import align
    rclpy.init()
    try:
        local=Local(rclpy.create_node('verify_door_only'))
        ok=asyncio.run(align(local,verify_only=True))
        print('GRASP_POSITION_OK' if ok else 'OUTSIDE_TOLERANCE')
        raise SystemExit(0 if ok else 2)
    finally:rclpy.shutdown()
