import rclpy,math,time
from nav2_msgs.action import Spin
from rclpy.action import ActionClient
rclpy.init();n=rclpy.create_node('door_final_yaw');c=ActionClient(n,Spin,'spin');assert c.wait_for_server(timeout_sec=6)
def read():
 ts,x,y,t=map(float,open('tf.log').readlines()[-1].split());print(ts,x,y,t);assert time.time()-ts<1.2 and math.hypot(x,y)<.045 and abs(t)<.19
 return t
t=read()
if abs(t)>.04:
 g=Spin.Goal();g.target_yaw=-t;g.time_allowance.sec=5
 f=c.send_goal_async(g);rclpy.spin_until_future_complete(n,f);h=f.result();assert h.accepted
 f=h.get_result_async();rclpy.spin_until_future_complete(n,f);print(f.result());time.sleep(1.4)
assert abs(read())<.055
