import rclpy,yaml,shutil
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically,GetParameters
rclpy.init();n=rclpy.create_node('nav_speed_setup')
def call(node,svc,typ,req):
 c=n.create_client(typ,'/'+node+'/'+svc)
 assert c.wait_for_service(timeout_sec=7),node
 f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=6);return f.result()
cfg=yaml.safe_load(open('nav.yaml'))
for node,name,value in [('velocity_smoother','max_velocity',[.20,0.,.36]),('velocity_smoother','min_velocity',[-.08,0.,-.36]),('controller_server','FollowPath.desired_linear_vel',.18),('controller_server','FollowPath.rotate_to_heading_angular_vel',.33)]:
 res=call(node,'set_parameters_atomically',SetParametersAtomically,SetParametersAtomically.Request(parameters=[Parameter(name,value=value).to_parameter_msg()]))
 print(node,name,res.result)
 if not res.result.successful:continue
 out=call(node,'get_parameters',GetParameters,GetParameters.Request(names=[name])).values[0]
 print(out.double_value,list(out.double_array_value))
 d=cfg[node]['ros__parameters']
 if '.' in name:d=d[name.split('.')[0]]
 d[name.split('.')[-1]]=value
cfg['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']['inflation_radius']=.22
shutil.copy('nav.yaml','nav.pre_fast13.yaml')
yaml.safe_dump(cfg,open('nav.yaml','w'))
