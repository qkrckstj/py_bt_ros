import rclpy
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node=rclpy.create_node("omx_act_feedback_relay")
pub=node.create_publisher(JointState,"/omx_act/joint_positions",5)
def relay(msg):
    out=JointState(header=msg.header,name=msg.name,position=msg.position)
    pub.publish(out)
sub=node.create_subscription(JointState,"/joint_states",relay,qos_profile_sensor_data)
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
