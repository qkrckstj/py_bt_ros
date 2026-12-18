"""Door-only Nav2 replay. Start manually on LIMO with the door reference TF running."""
import os, time, math, asyncio, yaml
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose, Spin
from navigation import navigate
from xml.etree import ElementTree as ET
class Door:
    def __init__(self):
        self.node=rclpy.create_node('door_retry')
        self.nav=ActionClient(self.node,NavigateToPose,'navigate_to_pose')
        self.spin=ActionClient(self.node,Spin,'spin')
    def report(self,text):print(text,flush=True)
    async def sample(self,key):
        time.sleep(1.2)
        with open('tf.log','rb') as f:
            f.seek(max(0,os.fstat(f.fileno()).st_size-1024))
            ts,x,y,t=map(float,f.readlines()[-1].split())
        print('measured',x,y,t,flush=True)
        if not 0<=time.time()-ts<1.2 or math.hypot(x,y)>1.50:
            return float('inf'),0
        return math.hypot(x,y),-t
    def wait(self,f,seconds):
        rclpy.spin_until_future_complete(self.node,f,timeout_sec=seconds)
        if not f.done():raise TimeoutError()
        return f.result()
    async def move(self,key,correction):
        if correction is None:
            client=self.nav
            p=yaml.safe_load(Path('../waypoints.yaml').read_text())['waypoints'][key]
            g=NavigateToPose.Goal();g.behavior_tree=os.path.abspath('door.xml')
            g.pose.header.frame_id='map';g.pose.header.stamp=self.node.get_clock().now().to_msg()
            g.pose.pose.position.x=p['x_m'];g.pose.pose.position.y=p['y_m']
            if key == 'door':  # door_approach_25cm
                g.pose.pose.position.x -= 0.25 * math.cos(p['yaw_rad'])
                g.pose.pose.position.y -= 0.25 * math.sin(p['yaw_rad'])
            g.pose.pose.orientation.z=p['orientation']['z'];g.pose.pose.orientation.w=p['orientation']['w']
        else:
            client=self.spin;g=Spin.Goal();g.target_yaw=correction;g.time_allowance.sec=6
        if not client.wait_for_server(timeout_sec=5):return 'stop'
        h=self.wait(client.send_goal_async(g),8)
        if not h.accepted:return 'stop'
        try:r=self.wait(h.get_result_async(),35)
        except BaseException:
            self.wait(h.cancel_goal_async(),5)
            raise
        return {4:'succeeded',6:'aborted'}.get(r.status,'stop')
if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    e=ET.parse('default_bt.xml').find('.//RetryUntilSuccessful')
    rclpy.init()
    ok=asyncio.run(navigate(Door(),e[0].attrib['target'],int(e.attrib['num_attempts'])))
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
