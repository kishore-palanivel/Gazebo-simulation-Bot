#!/usr/bin/env python3
"""Read recorded Gazebo telemetry; truth is used only for offline evaluation."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sqlite3
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def stamp(t):return t.sec+t.nanosec*1e-9
def pose(p):
    q=p.orientation
    return [p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]


def summarize(trial):
    trial=Path(trial);db=sqlite3.connect(next((trial/'telemetry').glob('*.db3')))
    topics={i:(name,get_message(typ)) for i,name,typ in db.execute('select id,name,type from topics')}
    stats={};clock=None;future=0;raw_count=0;times=[];truth=[];truth_wall=[];odom=[];reasons=Counter();mission_epoch=None
    map_tf=None;tf_changes=[];clock_reversals=0;commands=Counter();frames=Counter();mission_states=Counter();wait_counts=Counter();home_message=None
    for tid,when,data in db.execute('select topic_id,timestamp,data from messages order by timestamp'):
        name,kind=topics[tid]
        if name not in stats:stats[name]=dict(count=0,start_ns=when,end_ns=when)
        stats[name]['count']+=1;stats[name]['end_ns']=when
        if name not in ('/clock','/scan_raw','/odom','/evaluation/ground_truth','/safety/status','/tf','/cmd_vel','/sim/cmd_vel','/mission/state','/mission/home_pose'):continue
        msg=deserialize_message(data,kind)
        if name=='/clock':
            current=stamp(msg.clock)
            if clock is not None and current<clock:clock_reversals+=1
            clock=current
        elif name=='/scan_raw' and clock is not None:
            raw_count+=1;future+=stamp(msg.header.stamp)>clock+1e-9
        elif name=='/evaluation/ground_truth':
            times.append(stamp(msg.header.stamp));truth.append(pose(msg.pose.pose));truth_wall.append(when*1e-9)
        elif name=='/odom':odom.append((stamp(msg.header.stamp),pose(msg.pose.pose)))
        elif name=='/mission/home_pose':home_message=msg
        elif name=='/safety/status':reasons[json.loads(msg.data)['reason']]+=1
        elif name=='/mission/state':
            status=json.loads(msg.data)
            if 'elapsed' in status and mission_epoch is None:mission_epoch=when*1e-9-status['elapsed']
            mission_states[status.get('state','unknown')]+=1
            if status.get('reason','').startswith('Waiting for temporarily failed frontiers'):wait_counts['frontier_cooldown']+=1
            if status.get('home_connected') is False:wait_counts['home_disconnected']+=1
        elif name in ('/cmd_vel','/sim/cmd_vel'):
            if math.hypot(msg.linear.x,msg.linear.y)>1e-5:commands[name+'_translation']+=1
            if abs(msg.linear.y)>1e-3:commands[name+'_lateral']+=1
            if msg.linear.x>1e-3:commands[name+'_forward']+=1
            if msg.linear.x< -1e-3:commands[name+'_reverse']+=1
            if msg.linear.y>1e-3:commands[name+'_left']+=1
            if msg.linear.y< -1e-3:commands[name+'_right']+=1
            if abs(msg.linear.x)>1e-3 and abs(msg.linear.y)>1e-3:commands[name+'_diagonal']+=1
            if msg.angular.z>1e-3:commands[name+'_ccw']+=1
            if msg.angular.z< -1e-3:commands[name+'_cw']+=1
        elif name=='/tf':
            for tf in msg.transforms:
                frame=tf.header.frame_id+'->'+tf.child_frame_id;frames[frame]+=1
                if frame!='map->odom':continue
                t=tf.transform.translation;q=tf.transform.rotation
                value=(stamp(tf.header.stamp),t.x,t.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
                if map_tf is not None:
                    angle=abs(math.atan2(math.sin(value[3]-map_tf[3]),math.cos(value[3]-map_tf[3])))
                    tf_changes.append((math.dist(value[1:3],map_tf[1:3]),angle,value[0]-map_tf[0]))
                map_tf=value
    for s in stats.values():
        s['wall_span_s']=(s['end_ns']-s['start_ns'])*1e-9
        s['hz']=(s['count']-1)/max(s['wall_span_s'],1e-9)
    odom_error=None
    if truth and odom:
        truth=np.asarray(truth);times=np.asarray(times);truth[:,2]=np.unwrap(truth[:,2])
        observed=np.asarray([p for t,p in odom]);ot=np.asarray([t for t,p in odom])
        reference=np.column_stack([np.interp(ot,times,truth[:,i]) for i in range(3)])
        angle=observed[0,2]-reference[0,2];c,s=math.cos(angle),math.sin(angle)
        reference[:,:2]=(reference[:,:2]-reference[0,:2])@np.array([[c,s],[-s,c]])+observed[0,:2]
        errors=np.linalg.norm(observed[:,:2]-reference[:,:2],axis=1)
        odom_error=dict(position_rmse_m=float(np.sqrt(np.mean(errors**2))),max_position_error_m=float(max(errors)),final_position_error_m=float(errors[-1]))
    recovery_progress=[]
    event_files=list(trial.glob('results/*/events.json'))
    if event_files and truth_wall and mission_epoch is not None:
        events=json.loads(event_files[0].read_text());wall=np.asarray(truth_wall)
        coordinates=np.asarray(truth)[:,:2]
        stuck=[e for e in events if e.get('event')=='motion_timeout']
        for i,event in enumerate(stuck):
            absolute=mission_epoch+event['wall_s'];index=min(int(np.searchsorted(wall,absolute)),len(wall)-1)
            end=(mission_epoch+stuck[i+1]['wall_s']) if i+1<len(stuck) else math.inf
            indices=np.flatnonzero((wall>=absolute)&(wall<end))
            moved=[j for j in indices if np.linalg.norm(coordinates[j]-coordinates[index])>=.12]
            recovery_progress.append(dict(event_wall_s=event['wall_s'],truth_progress_recovered=bool(moved),
                seconds_to_12cm_progress=float(wall[moved[0]]-absolute) if moved else None))
    wall_accuracy=None
    snapshots=list(trial.glob('results/*/navigation_snapshot.npz'))
    if home_message is not None and snapshots and len(truth) and (trial/'invocation.json').exists():
        from scipy.ndimage import distance_transform_edt
        import sys
        root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'src/mecanum_bot_navigation'))
        from mecanum_bot_navigation.evaluation import evaluation_grid
        invocation=json.loads((trial/'invocation.json').read_text())
        world=(Path(invocation['arguments']['world']) if invocation['arguments'].get('world') else
               root/'src/mecanum_bot_navigation/worlds'/(invocation['arguments']['maze']+'.world'))
        gt_free,gt_origin,gt_res=evaluation_grid(world,resolution=.05,radius=0.)
        distances=distance_transform_edt(gt_free)*gt_res
        home_time=stamp(home_message.header.stamp);map_home=pose(home_message.pose)
        truth_home=[float(np.interp(home_time,np.asarray(times),np.asarray(truth)[:,i])) for i in range(3)]
        with np.load(snapshots[0]) as snapshot:
            rows,cols=np.where(snapshot['grid']>=50);resolution=float(snapshot['resolution']);ox,oy,origin_yaw=snapshot['origin']
            x=(cols+.5)*resolution;y=(rows+.5)*resolution
            mx=ox+math.cos(origin_yaw)*x-math.sin(origin_yaw)*y
            my=oy+math.sin(origin_yaw)*x+math.cos(origin_yaw)*y
            angle=truth_home[2]-map_home[2];dx=mx-map_home[0];dy=my-map_home[1]
            wx=truth_home[0]+math.cos(angle)*dx-math.sin(angle)*dy
            wy=truth_home[1]+math.sin(angle)*dx+math.cos(angle)*dy
            rr=np.floor((wy-gt_origin[1])/gt_res).astype(int);cc=np.floor((wx-gt_origin[0])/gt_res).astype(int)
            valid=(rr>=0)&(cc>=0)&(rr<gt_free.shape[0])&(cc<gt_free.shape[1])
            errors=distances[rr[valid],cc[valid]]
            if len(errors):
                wall_accuracy=dict(method='occupied map cell centres to nearest rasterized world wall; initial HOME SE(2)',
                    resolution_m=gt_res,occupied_points=len(rows),points_in_world_bounds=int(sum(valid)),
                    mean_distance_m=float(np.mean(errors)),median_distance_m=float(np.median(errors)),
                    p95_distance_m=float(np.percentile(errors,95)),max_distance_m=float(max(errors)))
    report=dict(recording_complete=(trial/'telemetry/metadata.yaml').exists(),topics=stats,raw_scans_ahead_of_received_clock=future,raw_scans_checked=raw_count,
                clock_reversals=clock_reversals,safety_status_counts=dict(reasons),command_counts=dict(commands),
                mission_state_counts=dict(mission_states),deliberate_wait_status_counts=dict(wait_counts),
                tf_frames=dict(frames),odom_vs_initially_aligned_truth=odom_error,stuck_event_progress=recovery_progress,
                map_wall_accuracy=wall_accuracy,
                maximum_map_correction_translation_m=max((x[0] for x in tf_changes),default=None),
                maximum_same_stamp_map_correction_m=max((x[0] for x in tf_changes if abs(x[2])<1e-9),default=None))
    (trial/'telemetry_summary.json').write_text(json.dumps(report,indent=2))
    return report


if __name__=='__main__':
    for trial in __import__('sys').argv[1:]:
        report=summarize(trial);print(trial,json.dumps({k:v for k,v in report.items() if k!='topics'}))
