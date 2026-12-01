import numpy as np
from pathlib import Path

from mecanum_bot_navigation.astar_planner import inflate_obstacles_metric
from mecanum_bot_navigation.mission_policy import widest_actionable_clearance
from mecanum_bot_navigation.navigation import ExplorationMemory,FrontierGoal,frontier_goals


def test_falls_back_to_widest_home_connected_tier_with_a_goal():
    wide=np.ones((7,9),dtype=bool)
    medium=wide.copy();medium[3,4]=False
    narrow=wide.copy();narrow[3,4]=False
    masks=[(.35,wide),(.32,medium),(.30,narrow)]
    checked=[]
    selected=widest_actionable_clearance(masks,(3,1),(3,7),
        lambda radius,mask:checked.append(radius) or radius==.32)
    assert selected is not None
    assert selected[0]==.32
    assert checked==[.35,.32]


def test_never_selects_a_goal_tier_that_disconnects_home():
    wide=np.ones((7,9),dtype=bool)
    disconnected=wide.copy();disconnected[:,4]=False
    masks=[(.35,disconnected)]
    assert widest_actionable_clearance(masks,(3,1),(3,7),lambda *_:True) is None


def test_captured_rotated_obstacle_failure_uses_wider_actionable_safe_tier():
    data=np.load(Path(__file__).parent/'data/frontier_clearance_obstacle_repro.npz')
    grid=data['grid'];resolution=float(data['resolution']);origin=data['origin']
    def cell(point):return (int((point[1]-origin[1])/resolution),
                            int((point[0]-origin[0])/resolution))
    start,home=cell(data['start']),cell(data['home'])
    memory=ExplorationMemory(viewpoint_separation=2*.06+np.sqrt(2)*resolution)
    offsets=data['signature_offsets'];points=data['signature_points']
    for index,world in enumerate(data['completed_worlds']):
        signature=frozenset(map(tuple,points[offsets[index]:offsets[index+1]]))
        memory.complete(FrontierGoal(start,tuple(world),signature,0.))
    unknown=inflate_obstacles_metric(np.where(grid<0,100,0),.2475,resolution)
    masks=[(radius,(grid==0)&~inflate_obstacles_metric(grid,radius,resolution)&~unknown)
           for radius in (.3475,.3175,.2975)]
    to_world=lambda cell:(origin[0]+(cell[1]+.5)*resolution,
                          origin[1]+(cell[0]+.5)*resolution)
    checked=[]
    def actionable(radius,free):
        goals,_=frontier_goals(grid,free,start,resolution,to_world,memory,28.5,4,.3,.6)
        checked.append((radius,len(goals)))
        return bool(goals)
    selected=widest_actionable_clearance(masks,start,home,actionable)
    assert checked[:2]==[(.3475,0),(.3175,13)]
    assert selected is not None and selected[0]==.3175
