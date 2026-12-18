"""Plan in the successful door pose frame. Map yaw in degrees, local yaw in radians."""
from math import sin,cos,radians,degrees,tan,atan2,hypot,ceil,isfinite

def world(door,p):
    a=radians(door[2]);x,y,t=p
    return [door[0]+x*cos(a)-y*sin(a),door[1]+x*sin(a)+y*cos(a),door[2]+degrees(t)]

def entry(door):
    return world(door,(-.50,.075,-.17))

def path(door,local):
    x,y,t=local
    if not all(map(isfinite,local)) or not (-.62<=x<=-.36 and abs(y)<=.13 and abs(t)<=.38):
        raise ValueError('Outside approach corridor')
    length=-x-.12
    result=[]
    for i in range(61):
        u=i/60
        slope=length*tan(t)
        lateral=y*(1-3*u*u+2*u**3)+slope*u*(1-u)**2
        dy=y*6*u*(u-1)+slope*(1-u)*(1-3*u)
        result.append(world(door,(x+length*u,lateral,atan2(dy,length))))
    result.extend(world(door,(-n*.005,0.,0.)) for n in range(23,-1,-1))
    if max(abs(b[2]-a[2]) for a,b in zip(result,result[1:]))>3:
        raise ValueError('Entry misaligned')
    return result
