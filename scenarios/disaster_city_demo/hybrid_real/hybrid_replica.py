"""Visual-only replica using locally republished real observations."""
import math,time,json
from pathlib import Path
import rclpy
from geometry_msgs.msg import PoseStamped,TransformStamped
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray,Marker
from tf2_ros import TransformBroadcaster

class Replica:
    def init(self,webots_node,properties):
        self.robot=webots_node.robot;self.body=self.robot.getSelf()
        self.translation=self.body.getField('translation');self.rotation=self.body.getField('rotation')
        initial=json.loads(Path(__file__).with_name('config').joinpath('environment.json').read_text())['real_offset']
        self.translation.setSFVec3f([initial[0],initial[1],.1482])
        self.rotation.setSFRotation([0.,0.,1.,initial[2]])
        if not rclpy.ok():rclpy.init()
        self.node=rclpy.create_node('hybrid_real_replica',use_global_arguments=False)
        self.last=None;self.pose=None;self.last_status=0.;self.snapshot_due=None;self.snapshot_done=False
        self.sub=self.node.create_subscription(PoseStamped,'/hybrid/real_pose',self.receive,10)
        self.pub=self.node.create_publisher(String,'/digital_twin/status',10)
        self.tf=TransformBroadcaster(self.node)
        self.sun=self.robot.getFromDef('LUNAR_SUN')
        self.sun_marker=self.robot.getFromDef('SUN_MARKER')
        self.last_sun=-1.
        self.sun_config=json.loads(Path(__file__).with_name('config').joinpath('shadow_sun.json').read_text())
        self.shadow_states={}
        self.shadow_sub=self.node.create_subscription(String,'/hybrid/mission_status',self.shadow_status,10)
        self.radio_shapes={}
        self.radio_sub=self.node.create_subscription(MarkerArray,'/exploration/radio_markers',self.radio,1)
    def radio(self,msg):
        # Original RViz radio geometry is also drawn in Webots by this visual-only supervisor.
        children=self.robot.getRoot().getField('children')
        for marker in msg.markers:
            if len(marker.points)<2:continue
            key=(marker.ns,marker.id)
            if key not in self.radio_shapes:
                ident=f'HYBRID_RADIO_{len(self.radio_shapes)}'
                color=marker.color
                children.importMFNodeFromString(-1,f'DEF {ident} Shape {{ appearance Appearance {{ material Material {{ emissiveColor {color.r} {color.g} {color.b} }} }} geometry IndexedLineSet {{ coord Coordinate {{ point [0 0 0, 0 0 0] }} coordIndex [0 1 -1] }} castShadows FALSE }}')
                shape=self.robot.getFromDef(ident).getField('geometry').getSFNode()
                self.radio_shapes[key]=(shape.getField('coord').getSFNode().getField('point'),shape.getField('coordIndex'))
            points,indices=self.radio_shapes[key]
            values=[[float(p.x),float(p.y),float(p.z)] for p in marker.points]
            ids=([v for i in range(0,len(values)-1,2) for v in (i,i+1,-1)]
                 if marker.type==Marker.LINE_LIST else [*range(len(values)),-1])
            # Fixed range rings normally update in place; links may change size.
            for field,items,kind in ((points,values,'Vec3f'),(indices,ids,'Int32')):
                while field.getCount()>len(items):field.removeMF(field.getCount()-1)
                for i,value in enumerate(items):
                    getattr(field,('setMF' if i<field.getCount() else 'insertMF')+kind)(i,value)

    def shadow_status(self,msg):
        try:self.shadow_states=json.loads(msg.data).get('shadow',{})
        except (ValueError,TypeError):pass

    def receive(self,msg):self.last=time.monotonic();self.pose=msg
    def step(self):
        rclpy.spin_once(self.node,timeout_sec=0.)
        solar_now=self.robot.getTime()
        if solar_now-self.last_sun >= .25:
            self.last_sun=solar_now
            from webots_ros2_limo.shadow_vendor.terrain import sun_direction
            c=self.sun_config
            vector=sun_direction(solar_now,c['elevation_deg'],c['initial_azimuth_deg'],c['azimuth_period_sim_seconds'])
            if self.sun:
                self.sun.getField('direction').setSFVec3f([-v for v in vector])
                self.sun.getField('castShadows').setSFBool(True)
            if self.sun_marker:self.sun_marker.getField('translation').setSFVec3f([30*v for v in vector])
            seconds=int(solar_now%86400)
            self.robot.setLabel(0,f'Time {seconds//3600:02d}:{seconds%3600//60:02d}:{seconds%60:02d} | Sun {(270.+solar_now/240.)%360.:.1f} deg',.02,.02,.035,0xFFFFFF,0,'Arial')
            self.robot.setLabel(10,'SHADOW FORECAST | terrain + sun model (not camera)',.02,.07,.028,0xFFFFFF,0,'Arial')
            for i,name in enumerate(('robot1','robot2','robot3','robot4')):
                state=self.shadow_states.get(name,{})
                color=0x88FFBB if state.get('allowed') else 0xFFBB44
                self.robot.setLabel(11+i,name+': '+state.get('reason','WAITING FOR DATA'),.02,.11+i*.032,.025,color,0,'Arial')
        now=time.monotonic();fresh=self.last is not None and now-self.last<1.5
        if fresh:
            p=self.pose.pose.position;q=self.pose.pose.orientation
            self.translation.setSFVec3f([p.x,p.y,.1482]);self.rotation.setSFRotation([0.,0.,1.,2*math.atan2(q.z,q.w)])
            t=TransformStamped();t.header=self.pose.header;t.child_frame_id='robot1/base_link'
            t.transform.translation.x=p.x;t.transform.translation.y=p.y;t.transform.rotation=q;self.tf.sendTransform(t)
        if now-self.last_status>.5:
            self.last_status=now
            self.pub.publish(String(data='following_real_pose' if fresh else 'waiting_for_readonly_real_observer'))
