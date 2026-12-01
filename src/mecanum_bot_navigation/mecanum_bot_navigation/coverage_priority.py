"""Estimate exploration value from the current map, never simulator geometry."""
import math
import numpy as np


def visible_unknown_indices(grid,cell,resolution,radius=3.,unknown_depth=.75):
    """Sample potential new scan coverage, occluded by known occupied cells.

    Unknown is an observation opportunity, not drivable space. Limit each ray's
    unknown depth so an unseen wall cannot imply unlimited space behind it.
    The result is sampled cell area, a ranking estimate rather than certified
    observable area. This function never modifies a map or a collision mask.
    """
    if resolution<=0 or radius<=0 or unknown_depth<=0:raise ValueError('Invalid coverage scale')
    angles=np.arange(72)*(2*math.pi/72)
    step=resolution*.75;lengths=np.arange(0.,radius+step/2,step)
    rr=np.floor(cell[0]+.5+np.sin(angles)[:,None]*lengths/resolution).astype(int)
    cc=np.floor(cell[1]+.5+np.cos(angles)[:,None]*lengths/resolution).astype(int)
    valid=(rr>=0)&(cc>=0)&(rr<grid.shape[0])&(cc<grid.shape[1])
    rows=np.clip(rr,0,grid.shape[0]-1);cols=np.clip(cc,0,grid.shape[1]-1)
    values=grid[rows,cols]
    before_wall=np.cumsum((values>=50)|~valid,axis=1)==0
    unknown=(values<0)&valid&before_wall
    within_depth=np.cumsum(unknown,axis=1)*step<=unknown_depth
    indices=(rows*grid.shape[1]+cols)[unknown&within_depth]
    return np.unique(indices)


def visible_unknown_area(grid,cell,resolution,radius=3.,unknown_depth=.75):
    return float(len(visible_unknown_indices(grid,cell,resolution,radius,unknown_depth))*resolution*resolution)


def coverage_score(approach_cost,unknown_area):
    """Penalize tiny map holes without abandoning useful nearby frontiers.

    A bounded penalty preserves spatial locality. An unrestricted gain/travel
    ratio can repeatedly send the robot across the maze for optimistic gains.
    The penalty never removes a small frontier: it remains available for cleanup.
    Approach cost retains the existing clearance/proximity/cluster preferences.
    """
    return approach_cost+8.*math.exp(-max(0.,unknown_area)/.05)
