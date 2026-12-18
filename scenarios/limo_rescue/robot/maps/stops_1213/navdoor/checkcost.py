import rclpy,numpy as np
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node("inspect_local");d={}
for k,typ in [("/local_costmap/costmap",OccupancyGrid),("/odom",Odometry),("/scan",LaserScan)]:n.create_subscription(typ,k,lambda v,k=k:d.update({k:v}),qos_profile_sensor_data)
for _ in range(400):
 rclpy.spin_once(n,timeout_sec=.1)
 if len(d)==3:break
p=d["/odom"].pose.pose;t=2*np.arctan2(p.orientation.z,p.orientation.w);c,s=np.cos(t),np.sin(t)
m=d["/local_costmap/costmap"];o=m.info.origin.position;y,x=np.where(np.array(m.data).reshape(-1,m.info.width)==100)
u=np.stack([x+.5,y+.5],1)*m.info.resolution+[o.x-p.position.x,o.y-p.position.y];u=u@[[c,-s],[s,c]]
m=d['/scan'];a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment;r=np.array(m.ranges);v=np.stack([r*np.cos(a)+.103,r*np.sin(a)],1)[r>.07]
print('cost',u[(abs(u[:,1])<.21)&(abs(u[:,0])<.31)].round(3));print('scan',v[abs(v[:,1])<.19][::8].round(3))
