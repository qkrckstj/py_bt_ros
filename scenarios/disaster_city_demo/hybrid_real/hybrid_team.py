"""Current TeamBT with per-robot spatial ownership; no physical execution here."""
import math
import numpy as np
from webots_ros2_limo.exploration_runtime import TeamBT
from webots_ros2_limo.exploration_policy import FrontierGrid
from webots_ros2_limo.exploration_bt import Status
from webots_ros2_limo.exploration_radio import RadioNetwork

class OwnedGrid:
    def __init__(self, grid, layout, robot):
        self.grid=grid
        rows,cols=np.indices(grid.cells.shape)
        u,v=(cols+.5)*grid.resolution,(rows+.5)*grid.resolution
        c,s=math.cos(grid.origin[2]),math.sin(grid.origin[2])
        x,y=grid.origin[0]+c*u-s*v,grid.origin[1]+s*u+c*v
        r=.34 if robot=='robot1' else .30
        a,b,d,e=layout.bounds
        self.allowed=(x>=a+r)&(x<=d-r)&(y>=b+r)&(y<=e-r)
        a,b,d,e=layout.real_bounds
        if robot=='robot1':self.allowed&=(x>=a+r)&(x<=d-r)&(y>=b+r)&(y<=e-r)
        else:self.allowed&=~((x>=a-r)&(x<=d+r)&(y>=b-r)&(y<=e+r))
        self.safe=grid.safe & self.allowed
        # Retain only genuine frontiers; ownership edges are not new frontiers.
        self.candidates=[g for g in grid.candidates if self.allowed[grid.index(g.xy)]]
    def __getattr__(self,key):
        grid=self.__dict__.get('grid')
        if grid is None:raise AttributeError(key)
        return getattr(grid,key)
    def distances(self,position,allowed=None):
        return self.grid.distances(position,allowed=self.allowed if allowed is None else self.allowed & allowed)

class HybridTeamBT(TeamBT):
    def __init__(self,*args,layout,config,**kwargs):
        self.layout=layout
        self.allow_support_jobs=True  # Support searches use each robot's owned grid.
        super().__init__(*args,radio=RadioNetwork(config['base'],config['radio_range'],.5),**kwargs)
        from parallel_assignment import ParallelAssignment
        if self.assignment:self.assignment.close()
        self.assignment=ParallelAssignment(self.robots)
    def assignment_grid(self,name):return OwnedGrid(self.grid,self.layout,name)
    def route_allowed(self,name,points):
        return self.layout.path_allowed(name,points,.34 if name=='robot1' else .30)
    def route_connected(self,name,points):
        if not points or set(self.states)!=set(self.robots):return False
        positions=self.positions()
        if any(p is None for p in positions.values()):return False
        return all(self.radio.allows(positions,name,p,safe=False) for p in points)
    def communication_available(self):
        if any(self.states.get(n,({},0))[0].get('position') is None for n in self.robots):return False
        return super().communication_available()
    def pause(self,phase):
        # An absent physical observation must not authorize motion from invented positions.
        # The regular async allocator handles idle/ready robots independently once inputs exist.
        return super().pause(phase)
