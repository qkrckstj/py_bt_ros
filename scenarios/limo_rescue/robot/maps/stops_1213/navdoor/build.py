import yaml,pathlib
s=pathlib.Path('../nav.inspect').read_text().split('                remappings=')[0].split('    params_file =')[0]
d=yaml.safe_load(s.replace('odometry/filtered','odom'))
def cfg(k):return d[k]['ros__parameters']
c=cfg('controller_server');c['progress_checker'].update(required_movement_radius=.02,movement_time_allowance=10.)
c['general_goal_checker'].update(xy_goal_tolerance=.023,yaw_goal_tolerance=.035)
c['FollowPath']=dict(plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',desired_linear_vel=.067,lookahead_dist=.16,use_velocity_scaled_lookahead_dist=False,rotate_to_heading_angular_vel=.25,rotate_to_heading_min_angle=.32,min_approach_linear_velocity=.027,approach_velocity_scaling_dist=.11,regulated_linear_scaling_min_speed=.03,use_cost_regulated_linear_velocity_scaling=False,transform_tolerance=.4,max_angular_accel=.65)
cfg('velocity_smoother').update(max_velocity=[.08,0.,.29],min_velocity=[-.08,0.,-.29],velocity_timeout=.4)
cfg('planner_server')['GridBased']['tolerance']=.025
cfg('bt_navigator').pop('default_nav_to_pose_bt_xml',None);cfg('bt_navigator').pop('default_nav_through_poses_bt_xml',None)
for k in ('local_costmap','global_costmap'):
 b=d[k][k]['ros__parameters'];b.update(update_frequency=6.,publish_frequency=2.);b['obstacle_layer']['scan']['inf_is_valid']=True
open('nav.yaml','w').write(yaml.safe_dump(d))
