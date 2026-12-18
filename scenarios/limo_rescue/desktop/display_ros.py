"""Publish display-only topics in an isolated laptop ROS domain."""
import base64, io, json, math, zlib
from PIL import Image
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid,Path
from geometry_msgs.msg import PoseStamped,Point
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import String
from builtin_interfaces.msg import Duration

def pose(x,y,a,stamp,z=.05):
    p=PoseStamped()
    p.header.frame_id='map'
    p.header.stamp=stamp
    p.pose.position.x=float(x)
    p.pose.position.y=float(y)
    p.pose.position.z=float(z)
    p.pose.orientation.z=math.sin(a/2)
    p.pose.orientation.w=math.cos(a/2)
    return p

def marker(kind,key,p,color,scale,text=''):
    m=Marker()
    m.header=p.header
    m.id=key
    m.type=kind
    m.pose=p.pose
    m.scale.x,m.scale.y,m.scale.z=scale
    m.color.r,m.color.g,m.color.b=color
    m.color.a=1.
    m.lifetime=Duration(sec=2)
    m.text=text
    return m

class Display:
    def __init__(self):
        rclpy.init(args=[])
        self.node=rclpy.create_node('door_bt_display',enable_rosout=False)
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        def pub(kind,name):return self.node.create_publisher(kind,'/door_view/'+name,q)
        self.grid=pub(OccupancyGrid,'map')
        self.marks=pub(MarkerArray,'markers')
        self.trail=pub(Path,'trail')
        self.status=pub(String,'status')
        self.points=[]
        self.start=None
        self.last=None
    def update(self,d):
        stamp=self.node.get_clock().now().to_msg()
        bt=d['bt']
        self.status.publish(String(data=json.dumps(bt)))
        if 'grid' in d:
            g=d['grid']
            meta=g['meta']
            img=Image.open(io.BytesIO(zlib.decompress(base64.b64decode(g['pgm'])))).convert('L')
            m=OccupancyGrid()
            m.header.frame_id='map'
            m.header.stamp=stamp
            m.info.width,m.info.height=img.size
            m.info.resolution=float(meta['resolution'])
            m.info.origin=pose(*meta['origin'],stamp,0.).pose
            m.data=[100 if b<90 else (0 if b>191 else -1) for b in img.transpose(Image.Transpose.FLIP_TOP_BOTTOM).getdata()]
            self.grid.publish(m)
            self.start=g['start']
        sky=(.02,.54,1.)
        orange=(1.,.37,.04)
        green=(.02,.68,.4)
        marks=MarkerArray()
        add=marks.markers.append
        if self.start:
            goal=bt['goal']
            for i,(label,xy,color) in enumerate([('START',self.start,green),('DOOR',(goal['x'],goal['y'],goal['yaw_deg']),orange)]):
                x,y,a=xy
                add(marker(Marker.ARROW,i,pose(x,y,math.radians(a),stamp),color,(.26,.045,.09)))
                add(marker(Marker.TEXT_VIEW_FACING,3+i,pose(x,y-.18,0.,stamp,.12),color,(0.,0.,.125),label))
        if d.get('pose'):
            x,y,a=d['pose']
            p=pose(x,y,a,stamp,.12)
            add(marker(Marker.ARROW,10,p,sky,(.39,.10,.17)))
            if not self.last or math.dist((x,y),self.last)>.018:
                self.last=(x,y)
                self.points.append(p)
                self.points=self.points[-1800:]
                self.trail.publish(Path(header=p.header,poses=self.points))
        if d.get('xy'):
            s=marker(Marker.POINTS,11,pose(0,0,0,stamp,.08),(.91,.12,.29),(.044,.044,.04))
            s.points=[Point(x=float(x),y=float(y)) for x,y in d['xy']]
            add(s)
        op=next((name for name,v in bt['steps'].items() if v in ('running','failure')),bt['state'])
        text=('PREVIEW' if bt['preview'] else 'LIVE')+'  /  '+op
        add(marker(Marker.TEXT_VIEW_FACING,12,pose(.20,6.98,0,stamp,.15),(.10,.18,.28),(.0,.0,.16),text))
        self.marks.publish(marks)
        rclpy.spin_once(self.node,timeout_sec=0.)
    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
