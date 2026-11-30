"""Build frontier snapshots outside ROS callbacks; retain only newest pending map."""
import time
import numpy as np
from webots_ros2_limo.exploration_policy import FrontierGrid

def prepare_grid(data,height,width,resolution,origin,bounds):
    started=time.monotonic()
    grid=FrontierGrid(np.frombuffer(data,dtype=np.int8).reshape(height,width),
        resolution,origin,clearance=.3,spacing=.6,bounds=bounds,min_frontier_length=.3)
    return grid,time.monotonic()-started
