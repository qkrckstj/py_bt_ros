"""Read-only telemetry for a laptop SSH client. No robot command interface."""
import base64
import json
import math
import os
from pathlib import Path
import signal
import time
import zlib
import yaml

signal.signal(signal.SIGPIPE, signal.SIG_DFL)
root = Path.home()
maps = root/'maps/stops_1213'
state = root/'.cache/door_bt/view.json'

def send(**data):
    print(json.dumps(data, separators=(',',':'), allow_nan=False), flush=True)

def get_status():
    try:
        d = json.loads(state.read_text())
        now = time.monotonic()
        if now < d['updated']:
            return None
        if d['state'] == 'running' and not Path('/proc',str(d['pid'])).is_dir():
            d['state'] = 'interrupted'
        if d['state'] != 'running' and now-d['updated'] > 12:
            return None
        d['elapsed'] = round((now if d['state']=='running' else d['updated'])-d['start'],1)
        return d
    except (OSError, ValueError, KeyError):
        return None

def map_info():
    meta = yaml.safe_load((maps/'map.yaml').read_text())
    data = (maps/meta['image']).read_bytes()
    marks = yaml.safe_load((maps/'waypoints.yaml').read_text())['waypoints']
    return dict(pgm=base64.b64encode(zlib.compress(data)).decode(), meta=meta,
                start=[marks['start'][key] for key in ('x_m','y_m','yaw_deg')])

class Sensors:
    def __init__(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data as qos
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        import tf2_ros
        self.ros = rclpy
        self.node = rclpy.create_node('door_view_reader_'+str(os.getpid()), enable_rosout=False)
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf, self.node)
        self.scan = self.odom = None
        for cls,name in ((Odometry,'odom'), (LaserScan,'scan')):
            self.node.create_subscription(cls,'/'+name,lambda m,k=name:setattr(self,k,m),qos)

    def recent(self,m,limit=.65):
        if m is None:return False
        delta = self.node.get_clock().now().nanoseconds - self.ros.time.Time.from_msg(m.header.stamp).nanoseconds
        return -.1 < delta*1e-9 < limit

    def frame(self):
        data = {}
        if self.recent(self.odom):
            v = self.odom.twist.twist
            if all(map(math.isfinite,(v.linear.x,v.angular.z))):
                data['speed'] = [round(v.linear.x,3),round(v.angular.z,3)]
        try:
            tr = self.tf.lookup_transform('map','base_link',self.ros.time.Time())
            if self.recent(tr):
                p,q=tr.transform.translation,tr.transform.rotation
                data['pose']=[p.x,p.y,2*math.atan2(q.z,q.w)]
        except Exception:
            pass
        m=self.scan
        if self.recent(m):
            try:
                tr=self.tf.lookup_transform('map',m.header.frame_id,self.ros.time.Time.from_msg(m.header.stamp))
                p,q=tr.transform.translation,tr.transform.rotation
                t=m.angle_min+2*math.atan2(q.z,q.w)
                data['xy']=[[round(p.x+r*math.cos(t+i*m.angle_increment),3),round(p.y+r*math.sin(t+i*m.angle_increment),3)]
                            for i,r in enumerate(m.ranges) if math.isfinite(r) and m.range_min<=r<=min(m.range_max,10.)]
            except Exception:
                pass
        return data

def main():
    sensors=None
    run=None
    heartbeat=0
    while True:
        d=get_status()
        if not d:
            if run:
                send(idle=True)
                return
            if time.monotonic()-heartbeat>5:
                send(idle=True)
                heartbeat=time.monotonic()
            time.sleep(.4)
            continue
        if run!=d['run']:
            run=d['run']
            send(bt=d,grid=map_info())
        if sensors is None:
            import rclpy
            rclpy.init(args=[])
            sensors=Sensors()
        end=time.monotonic()+.18
        while time.monotonic()<end:
            sensors.ros.spin_once(sensors.node,timeout_sec=.025)
        send(bt=get_status() or d,**sensors.frame())

if __name__=='__main__':
    main()
