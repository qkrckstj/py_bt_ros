from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
import rclpy,yaml,time,os,math
rclpy.init();n=rclpy.create_node('bt_door_once');c=ActionClient(n,NavigateToPose,'navigate_to_pose')
assert c.wait_for_server(timeout_sec=8)
p=yaml.safe_load(open('../waypoints.yaml'))['waypoints']['door']
g=NavigateToPose.Goal();g.behavior_tree=os.path.abspath('door.xml');g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg()
g.pose.pose.position.x=p['x_m'];g.pose.pose.position.y=p['y_m'];g.pose.pose.orientation.z=p['orientation']['z'];g.pose.pose.orientation.w=p['orientation']['w']
f=c.send_goal_async(g);rclpy.spin_until_future_complete(n,f);h=f.result();assert h.accepted
f=h.get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=35)
if not f.done():
 k=h.cancel_goal_async();rclpy.spin_until_future_complete(n,k);raise SystemExit('cancelled')
print(f.result());assert f.result().status==4
time.sleep(1.2)
ts,x,y,t=map(float,open('tf.log').readlines()[-1].split());print(ts,x,y,t);assert time.time()-ts<1 and math.hypot(x,y)<.04 and abs(t)<.06
