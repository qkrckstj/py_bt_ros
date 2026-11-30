from disaster_city.peer_avoidance import cone_risk,filter_command

def robot(x,y,yaw=0,vx=0,vy=0):return dict(xy=[x,y],yaw=yaw,velocity=[vx,vy])

def test_approaching_and_departing():
 a=robot(0,0);b=robot(1,0,vx=-.2)
 assert cone_risk(a,b,[.2,0])
 assert not cone_risk(a,robot(1,0,vx=.3),[.2,0])

def test_clear_command_and_stationary_work_robot():
 assert filter_command(0,[robot(0,0),robot(0,2)],.2,0)==(.2,0,'clear')
 assert filter_command(0,[robot(0,0),robot(.9,0)],.2,0)[2]!='clear'
 assert filter_command(0,[robot(0,0),robot(.9,0)],0,0)==(0,0,'clear')

def test_head_on_and_wall_blocked_turns():
 rs=[robot(0,0),robot(1.1,0,vx=-.2)]
 v,w,state=filter_command(0,rs,.2,0)
 assert state in ('avoid','brake') and v<=.1
 assert filter_command(0,rs,.2,0,lambda x,y:False)==(0,0,'brake')

def test_crossing_and_rear_neighbor():
 assert cone_risk(robot(0,0),robot(.3,.4,vy=-.2),[.2,0])
 assert filter_command(0,[robot(0,0),robot(-1,0)],.2,0)==(.2,0,'clear')
