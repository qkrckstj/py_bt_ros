"""Simulation range observations: private occupancy -> shared observed obstacle map.

The allocator gets only belief; truth is exclusively a sensor/environment input.
Task recognition remains a separate range/visibility event in Mission.
"""
import math
from PIL import Image, ImageFilter

class RangeObservation:
    def __init__(self, belief, truth, radius=3.):
        self.belief,self.truth,self.radius=belief,truth,radius
        self.revision=0
        self.last_positions={}

    def update(self, robots):
        changed=False; image=self.belief.image; truth=self.truth.image
        for r in robots:
            if not r['ready']:continue
            xy=r['xy'];previous=self.last_positions.get(r['id'])
            if previous and math.dist(previous,xy)<.4:continue
            self.last_positions[r['id']]=list(xy)
            for k in range(144):
                angle=k*math.tau/144;dx,dy=math.cos(angle),math.sin(angle)
                for step in range(1,round(self.radius/.05)+1):
                    x,y=xy[0]+dx*step*.05,xy[1]+dy*step*.05
                    px=int((x-self.truth.origin[0])/self.truth.resolution)
                    py=int((self.truth.top-y)/self.truth.resolution)
                    if not(0<=px<truth.width and 0<=py<truth.height):break
                    if truth.getpixel((px,py))<200:
                        # The observed surface and immediate beam-width neighbors only.
                        for ax in range(max(0,px-1),min(truth.width,px+2)):
                            for ay in range(max(0,py-1),min(truth.height,py+2)):
                                if truth.getpixel((ax,ay))<200 and image.getpixel((ax,ay))>=200:
                                    image.putpixel((ax,ay),0);changed=True
                        break
        if changed:
            self.belief.free=image.filter(ImageFilter.MinFilter(15)).resize(
                (self.belief.width,self.belief.height), Image.Resampling.NEAREST)
            self.belief.cache.clear();self.revision+=1
        return changed
