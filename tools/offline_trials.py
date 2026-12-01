#!/usr/bin/env python3
"""Idealized sensor/kinematic regression, explicitly NOT a Gazebo/SLAM trial.

Only this fixture reads world boxes to synthesize laser measurements and evaluate
coverage/collisions. The exploration planner receives the incrementally observed
map and exact fixture pose; it has no access to unobserved world geometry.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time
import resource
import xml.etree.ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mecanum_bot_navigation'))
from mecanum_bot_navigation.mecanum import Geometry
from mecanum_bot_navigation.astar_planner import astar,inflate_obstacles,inflate_obstacles_metric
from mecanum_bot_navigation.navigation import (frontier_goals,ExplorationMemory,inside,
    simplify_path,segment_clear,lookahead_target,tracking_velocity,swept_scan_limit,shortest_tree,prune_route)


class Fixture:
    def __init__(self,world,resolution=.05,spawn=None):
        self.res=resolution
        metadata=world.with_suffix('.json')
        self.spawn=tuple(spawn or (json.loads(metadata.read_text()).get('spawn',[1.,1.,.5]) if metadata.exists() else [1.,1.,.5]))
        root=ET.parse(world).getroot();boxes=[]
        for model in root.findall('./world/model'):
            for link in model.findall('link'):
                pose=[float(v) for v in link.findtext('pose','0 0 0 0 0 0').split()]
                for collision in link.findall('collision'):
                    box=collision.find('geometry/box/size')
                    if box is None:continue
                    size=[float(v) for v in box.text.split()]
                    if not pose[2]-size[2]/2<=.5<=pose[2]+size[2]/2:continue
                    boxes.append((pose,size))
        self.origin=min(min(p[0]-s[0]/2,p[1]-s[1]/2) for p,s in boxes)-.5
        extent=max(max(p[0]+s[0]/2,p[1]+s[1]/2) for p,s in boxes)+.5
        side=math.ceil((extent-self.origin)/self.res)
        self.truth=np.zeros((side,side),dtype=np.int16)
        for pose,size in boxes:
            r0,c0=self.cell((pose[0]-size[0]/2,pose[1]-size[1]/2))
            r1,c1=self.cell((pose[0]+size[0]/2-1e-7,pose[1]+size[1]/2-1e-7))
            self.truth[r0:r1+1,c0:c1+1]=100
        self.grid=np.full_like(self.truth,-1)
        self.physical=self.truth==0
        self.physical &= ~inflate_obstacles(self.truth,math.ceil(.25/self.res))
        self.evaluation_reachable=set(shortest_tree(self.physical,self.cell(self.spawn[:2]))[0])
        self.angles=np.linspace(-math.pi,math.pi,720,endpoint=False)
        self.steps=np.arange(0.,12.,self.res*.5)
        self.xy=np.stack((np.cos(self.angles),np.sin(self.angles)),axis=-1)

    def fractional(self,point):return ((point[1]-self.origin)/self.res,(point[0]-self.origin)/self.res)
    def cell(self,point):return tuple(math.floor(v) for v in self.fractional(point))
    def world(self,cell):return (self.origin+(cell[1]+.5)*self.res,self.origin+(cell[0]+.5)*self.res)

    def observe(self,pose):
        xy=np.stack((np.cos(self.angles+pose[2]),np.sin(self.angles+pose[2])),axis=-1)
        endpoints=np.asarray(pose[:2])[None,None,:]+xy[:,None,:]*self.steps[None,:,None]
        cols=np.floor((endpoints[:,:,0]-self.origin)/self.res).astype(int)
        rows=np.floor((endpoints[:,:,1]-self.origin)/self.res).astype(int)
        valid=(rows>=0)&(cols>=0)&(rows<self.truth.shape[0])&(cols<self.truth.shape[1])
        rr=np.clip(rows,0,self.truth.shape[0]-1);cc=np.clip(cols,0,self.truth.shape[1]-1)
        hit=(self.truth[rr,cc]>=50)|~valid
        first=np.argmax(hit,axis=1);first[~np.any(hit,axis=1)]=len(self.steps)-1
        visible=np.arange(len(self.steps))[None,:]<=first[:,None]
        visible &= valid
        self.grid[rr[visible],cc[visible]]=self.truth[rr[visible],cc[visible]]
        return self.steps[first]


def trial(world,limit,dynamic=False):
    fixture=Fixture(world);dynamic_patch=None;previous_observation=None;injected=False;injection_time=None;route_invalidations=0;pose=(*fixture.spawn[:2],0.);home=pose[:2];memory=ExplorationMemory()
    route=[];active=None;previous=(0.,0.);explore=actual_return=0.;initial_return=None;initial_shortest=[]
    returning=False;success=False;collisions=0;replans=0;plan_time=0.;idle=0
    points=[pose[:2]];targets=[];now=0.;last_map=-1.;last_plan=-1.;ranges=None;completed=False
    stall_since=0.;debug={}
    stop_reason='time limit';start_time=time.perf_counter();start_cpu=time.process_time();kinematics=Geometry(.05,.25,.25,120.)
    exploration_end=None
    while now<limit:
        if now-last_map>=.4:
            if dynamic and not injected and now>=25 and route:
                # Place an obstruction on the actual remaining route, outside the
                # current body, so this trial exercises route invalidation.
                remaining=.9;centre=None;previous_point=np.asarray(pose[:2])
                for vertex in route:
                    vertex=np.asarray(vertex);distance=np.linalg.norm(vertex-previous_point)
                    if distance>=remaining and distance>1e-8:
                        centre=previous_point+(vertex-previous_point)*remaining/distance;break
                    remaining-=distance;previous_point=vertex
                if centre is not None:
                    r,c=fixture.cell(centre);size=2
                    if 0<r-size and 0<c-size and r+size<fixture.truth.shape[0] and c+size<fixture.truth.shape[1]:
                        patch=(slice(r-size,r+size+1),slice(c-size,c+size+1))
                        if not np.any(fixture.truth[patch]):
                            dynamic_patch=(patch,fixture.truth[patch].copy());fixture.truth[patch]=100
                            fixture.physical=(fixture.truth==0)&~inflate_obstacles_metric(fixture.truth,.25,fixture.res)
                            injected=True;injection_time=now
            if dynamic_patch is not None and now-injection_time>8:
                patch,old=dynamic_patch;fixture.truth[patch]=old;dynamic_patch=None
                fixture.physical=(fixture.truth==0)&~inflate_obstacles_metric(fixture.truth,.25,fixture.res)
            previous_observation=np.asarray(pose[:2])
            ranges=fixture.observe(pose);last_map=now
            grid=fixture.grid
            blocked=inflate_obstacles_metric(grid,.35,fixture.res)
            unknown=inflate_obstacles_metric(np.where(grid<0,100,0),.25,fixture.res)
            free=(grid==0)&~blocked&~unknown
            preferred=free&~inflate_obstacles_metric(grid,.43,fixture.res)
            if route and any(not segment_clear(free,fixture.fractional(a),fixture.fractional(b)) for a,b in zip([pose[:2]]+route,route)):
                route=[];previous=(0.,0.);route_invalidations+=1
        cell=fixture.cell(pose[:2])
        if not inside(free,cell) or not free[cell]:
            stop_reason='fixture pose lost planning clearance';break
        clear=lambda a,b:segment_clear(free,fixture.fractional(a),fixture.fractional(b))
        if returning and math.dist(pose[:2],home)<.12:
            success=True;stop_reason='HOME reached';break
        if active and math.dist(pose[:2],active.world)<.14:
            memory.complete(active);active=None;route=[];previous=(0.,0.);last_plan=now
        if not route and now-last_plan>=1.:
            last_plan=now
            if returning:
                goal=fixture.cell(home)
            else:
                goals,raw=frontier_goals(grid,free,cell,fixture.res,fixture.world,memory,now)
                if not goals:
                    idle+=1
                    if idle<6:now+=.1;continue
                    completed=raw==0;returning=True;exploration_end=now;goal=fixture.cell(home)
                else:
                    idle=0;active=goals[0];goal=active.cell;targets.append(active.world)
            begin=time.perf_counter()
            cells=astar(np.where(free,0,100),cell,goal,inflate_radius_cells=0)
            plan_time+=time.perf_counter()-begin;replans+=1
            if not cells:
                stop_reason='no safe plan';break
            if returning and initial_return is None:
                initial_return=sum(math.dist(a,b)*fixture.res for a,b in zip(cells,cells[1:]))
                initial_shortest=[fixture.world(c) for c in cells]
            route=[fixture.world(c) for c in simplify_path(cells,free)]
            if len(route)>1 and clear(pose[:2],route[1]):route.pop(0)
            if returning and clear(route[-1],home):route.append(home)
        route=prune_route(pose[:2],route,.09,clear)
        if not route:
            previous=(0.,0.);now+=.1;continue
        target=lookahead_target(pose[:2],route,.65,clear)
        if target is None:route=[];now+=.1;continue
        speed=.45 if preferred[cell] else .20
        body,velocity=tracking_velocity(pose,target,previous,speed,.6,.05)
        endpoint=(pose[0]+velocity[0]*.25,pose[1]+velocity[1]*.25)
        if not clear(pose[:2],endpoint):
            body,velocity=tracking_velocity(pose,target,(0.,0.),speed,.6,.05)
            endpoint=(pose[0]+velocity[0]*.25,pose[1]+velocity[1]*.25)
            if not clear(pose[:2],endpoint):route=[];previous=(0.,0.);now+=.05;continue
        requested=math.hypot(*body)
        allowed=swept_scan_limit(ranges,-math.pi,2*math.pi/720,math.atan2(body[1],body[0]),.28,requested,.6,.25)
        factor=allowed/requested if requested>0 else 0.
        wheel_rates=kinematics.inverse((body[0]*factor,body[1]*factor,0.))
        actual_body=kinematics.forward(wheel_rates)
        previous=(float(actual_body[0]),float(actual_body[1]))
        new=(pose[0]+previous[0]*.05,pose[1]+previous[1]*.05,0.)
        if not segment_clear(fixture.physical,fixture.fractional(pose[:2]),fixture.fractional(new[:2])):
            collisions+=1;stop_reason='fixture collision';break
        d=math.dist(pose[:2],new[:2])
        if returning:actual_return+=d
        else:explore+=d
        if d>.00001:stall_since=now
        elif now-stall_since>8:
            debug=dict(pose=pose,target=target,route=route,body=body,velocity=velocity,allowed=allowed)
            stop_reason='fixture stalled';break
        pose=new;now+=.05
        if not points or math.dist(points[-1],pose[:2])>.08:points.append(pose[:2])
    covered=sum(fixture.grid[cell]==0 for cell in fixture.evaluation_reachable)/len(fixture.evaluation_reachable)*100
    artifacts=ROOT/'reports/offline/maps'/(("dynamic_" if dynamic else "")+world.stem)
    artifacts.mkdir(parents=True,exist_ok=True)
    pixels=np.where(fixture.grid<0,205,np.where(fixture.grid>=50,0,254)).astype(np.uint8)
    with (artifacts/'map.pgm').open('wb') as f:
        f.write(f'P5\n{pixels.shape[1]} {pixels.shape[0]}\n255\n'.encode());f.write(np.flipud(pixels).tobytes())
    (artifacts/'map.yaml').write_text(f'image: map.pgm\nresolution: {fixture.res}\norigin: [{fixture.origin}, {fixture.origin}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    (artifacts/'shortest_path.json').write_text(json.dumps({'frame':'fixture_world','home':home,'initial_return_grid_path':initial_shortest,'distance_m':initial_return},indent=2))
    (artifacts/'trajectory.json').write_text(json.dumps(points))
    return dict(test_type='ideal laser + exact pose + planar kinematics; NOT Gazebo/SLAM',
        world=world.name,success=success,stop_reason=stop_reason,total_mission_s=now,
        exploration_distance_m=explore,retrace_distance_m=explore,planned_return_distance_m=initial_return or 0.,
        actual_return_distance_m=actual_return,home_error_m=math.dist(home,pose[:2]),
        reachable_coverage_percent=covered,collisions=collisions,replans=replans,planning_s=plan_time,
        dynamic_obstacle_injected=injected,dynamic_obstacle_time_s=injection_time,route_invalidations=route_invalidations,
        completed_observations=len(memory.completed),exploration_policy_complete=completed,
        wall_runtime_s=time.perf_counter()-start_time,exploration_time_s=exploration_end,
        total_distance_m=explore+actual_return,actual_trajectory_distance_m=explore+actual_return,
        cpu_utilization_percent=100*(time.process_time()-start_cpu)/max(time.perf_counter()-start_time,1e-9),
        peak_process_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        kinematics='X roller inverse + saturation + forward model, yaw held zero in this fixture',trajectory=points,targets=targets,debug=debug)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--world',action='append',type=Path)
    parser.add_argument('--limit',type=float,default=900.)
    parser.add_argument('--dynamic-obstacle',action='store_true')
    args=parser.parse_args();out=ROOT/'reports/offline';out.mkdir(parents=True,exist_ok=True)
    worlds=args.world or list((ROOT/'src/mecanum_bot_navigation/worlds').glob('airmouse*.world'))
    for world in worlds:
        result=trial(world,args.limit,args.dynamic_obstacle)
        (out/(('dynamic_' if args.dynamic_obstacle else '')+world.stem+'.json')).write_text(json.dumps(result,indent=2))
        print(json.dumps({k:v for k,v in result.items() if k not in ('trajectory','targets')}),flush=True)
