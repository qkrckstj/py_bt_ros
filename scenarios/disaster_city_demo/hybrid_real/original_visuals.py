"""Publish hybrid state into the existing exploration RViz interfaces."""
import math
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
from webots_ros2_limo.exploration_observer import FlatObserver

PALETTE=[(1.,.2,.2),(.2,1.,.2),(.2,.4,1.),(1.,.7,.1)]

class OriginalVisuals:
    def __init__(self,node):
        self.node=node
        self.robots=node.create_publisher(MarkerArray,'/exploration/robots',1)
        self.goals=node.create_publisher(MarkerArray,'/exploration/goals',1)
        self.marker_publisher=node.create_publisher(MarkerArray,'/exploration/radio_markers',1)
        self.radio_range=node.bt.radio.radius
    def marker(self,name,index,kind,position,color):
        m=Marker();m.header.frame_id='map';m.header.stamp=self.node.get_clock().now().to_msg()
        m.ns=name;m.id=index;m.type=kind;m.action=Marker.ADD
        m.pose.position=Point(x=float(position[0]),y=float(position[1]),z=.2)
        m.pose.orientation.w=1.;m.color.r,m.color.g,m.color.b=color;m.color.a=1.
        return m
    def publish(self):
        node=self.node;robots=[Marker(action=Marker.DELETEALL)];goals=[Marker(action=Marker.DELETEALL)]
        for i,name in enumerate(['robot1','robot2','robot3','robot4']):
            p=node.positions.get(name)
            if p is None:continue
            arrow=self.marker('robots',i,Marker.ARROW,p,PALETTE[i]);yaw=node.yaws.get(name,0.)
            arrow.pose.orientation.z=math.sin(yaw/2);arrow.pose.orientation.w=math.cos(yaw/2)
            arrow.scale.x=.65;arrow.scale.y=.22;arrow.scale.z=.22;robots.append(arrow)
            label=self.marker('robot_names',i,Marker.TEXT_VIEW_FACING,p,PALETTE[i]);label.text=name;label.scale.z=.25;label.pose.position.z=.6;robots.append(label)
            task=node.bt.active.get(name)
            if task:
                goal=self.marker('frontier_goals',i,Marker.SPHERE,task['goal'],PALETTE[i]);goal.scale.x=goal.scale.y=goal.scale.z=.3;goals.append(goal)
        self.robots.publish(MarkerArray(markers=robots));self.goals.publish(MarkerArray(markers=goals))
        points={'base':node.bt.radio.base,**{n:p for n,p in node.positions.items() if p is not None}}
        FlatObserver.radio_markers(self,points,node.bt.radio.graph({n:p for n,p in node.positions.items() if p is not None}))
