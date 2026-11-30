"""Use the existing robot-owned forecast/detour controller for hybrid navigation."""
import time
from webots_ros2_limo.exploration_shadow_local import LocalShadowNavigation

class HybridShadowNavigation(LocalShadowNavigation):
    def __getattr__(self,key):return getattr(self.raw,key)
    @property
    def local_ready(self):return self.raw.local_ready
    @local_ready.setter
    def local_ready(self,value):self.raw.local_ready=value
    @property
    def pose_ready(self):return getattr(self.raw,'pose_ready',getattr(self.raw,'local_ready',False))
    @pose_ready.setter
    def pose_ready(self,value):self.raw.pose_ready=value
    def receive_points(self, points, age=0.):
        self.route=[tuple(p) for p in points]
        self.route_received=time.monotonic()-age


def departure_grid(grid, pose):
    """Match FrontierGrid's departure allowance; never clear measured obstacles."""
    import numpy as np
    row,col=grid.index(pose)
    h,w=grid.cells.shape
    if not (0<=row<h and 0<=col<w):return grid
    yy,xx=np.ogrid[:h,:w]
    squared=((yy-row)**2+(xx-col)**2)*grid.resolution**2
    free=(grid.cells>=0)&(grid.cells<25)
    safe=grid.safe | ((squared<=.38**2)&free&grid.allowed)
    body=squared<=grid.clearance**2+1e-9
    if grid.cells[row,col]==-1 and np.any(body&free) and not np.any(body&(grid.cells>=25)):
        safe |= body&(grid.cells==-1)&grid.allowed
    grid.safe=safe
    return grid
