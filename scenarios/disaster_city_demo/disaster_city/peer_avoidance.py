"""Small collision-cone-inspired velocity filter, not the paper's formal CBF controller."""
import math

DEFAULT_SEPARATION = .64


def cone_risk(a, b, velocity, horizon=2.5, separation=DEFAULT_SEPARATION):
    px,py=b['xy'][0]-a['xy'][0],b['xy'][1]-a['xy'][1]
    bx,by=b.get('velocity',[0.,0.])
    vx,vy=bx-velocity[0],by-velocity[1]
    vv=vx*vx+vy*vy
    t=max(0.,min(horizon,-(px*vx+py*vy)/vv)) if vv>1e-9 else 0.
    return math.hypot(px+t*vx,py+t*vy)<separation


def filter_command(index, robots, v, w, free=lambda x,y: True, separation=DEFAULT_SEPARATION, smooth=False, crossing_with=()):
    a=robots[index];x,y=a['xy'];yaw=a['yaw']
    peers=[(j,r) for j,r in enumerate(robots) if j!=index and math.dist(a['xy'],r['xy'])<2.5]
    if not peers or abs(v)<1e-5:return v,w,'clear'
    def safe(cv,cw):
        px,py,heading=x,y,yaw
        for k in range(1,26):
            mid=heading+cw*.05
            px+=cv*math.cos(mid)*.1;py+=cv*math.sin(mid)*.1;heading+=cw*.1
            if not free(px,py):return False
            for j,b in peers:
                bx,by=b.get('velocity',[0.,0.]);t=k*.1
                gap = math.hypot(px-b['xy'][0]-bx*t,py-b['xy'][1]-by*t)
                if j in crossing_with:
                    # At a coordinated crossing, enforce the bubble over the
                    # next two command ticks. Keep checking both chassis over
                    # the full horizon, even during a pullout.
                    if gap < .45 or (k <= 2 and gap < min(separation, math.dist(a['xy'], b['xy']))):
                        return False
                elif gap < separation:
                    return False
        return True
    if safe(v,w):return v,w,'clear'
    if smooth:
        # Keep the Nav2 turn while matching the pace of the robot ahead.
        for scale in (.8, .65, .5, .35, .2):
            if safe(v*scale, w*scale):
                return v*scale, w*scale, 'follow'
    if crossing_with:
        # Let Nav2 steer toward the assigned goal, without another side turn.
        return 0.,0.,'brake'
    # Consistent right-side preference breaks the symmetric head-on choice.
    for cv,cw in [(v*.5,-.6),(v*.5,.6),(v*.25,-.8),(v*.25,.8),(v*.25,w)]:
        if safe(cv,cw):return cv,cw,'avoid'
    return 0.,0.,'brake'
