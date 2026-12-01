#!/usr/bin/env python3
"""Isolated ROS/Gazebo trial with telemetry-based completion and retained evidence."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import resource
import signal
import subprocess
import time


def validate_mission(mission, evaluation):
    """Check per-run outcomes; missing telemetry cannot be counted as a pass.

    These checks do not certify the separate 20-run/10-layout campaign or
    shortest-path optimality, which require their own evidence.
    """
    if not mission or not evaluation:
        return None
    if not evaluation.get('truth_received') or not evaluation.get('contact_sensor_received'):
        return None
    home = evaluation.get('ground_truth_home_error_m')
    coverage = evaluation.get('reachable_coverage_percent')
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in (home, coverage)):
        return None
    return bool(mission.get('success') and mission.get('state') == 'MISSION_COMPLETE'
                and evaluation.get('state') == 'MISSION_COMPLETE'
                and evaluation.get('collisions') == 0 and home <= .10 and coverage >= 95.)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=900.)
    parser.add_argument('--maze',default='airmouse_practice')
    parser.add_argument('--world',type=Path,help='Optional external SDF fixture; --maze labels the report')
    parser.add_argument('--gui',action='store_true')
    parser.add_argument('--rviz',action='store_true')
    parser.add_argument('--record',action='store_true',help='Record synchronized runtime evidence')
    parser.add_argument('--spawn-x',type=float)
    parser.add_argument('--spawn-y',type=float)
    parser.add_argument('--spawn-yaw',type=float,default=0.)
    parser.add_argument('--domain-id',type=int,default=71)
    parser.add_argument('--label',default='')
    parser.add_argument('--dynamic-obstacle',action='store_true',help='Simulation-only temporary route obstruction')
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    out=root/'reports'/('live_'+args.maze)/(time.strftime('%Y%m%d_%H%M%S')+('_'+args.label if args.label else ''))
    out.mkdir(parents=True,exist_ok=True)
    env=os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(args.domain_id),ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(out/'ros_logs'),GAZEBO_MASTER_URI='http://127.0.0.1:'+str(11400+args.domain_id))
    world_name=str(args.world.resolve().with_suffix('')) if args.world else args.maze
    command=['ros2','launch','mecanum_bot_navigation','simulation.launch.py','maze:='+world_name,
             'output_dir:='+str(out/'results'),'gui:='+str(args.gui).lower(),'rviz:='+str(args.rviz).lower()]
    command.append('spawn_yaw:='+str(args.spawn_yaw))
    for key in ('spawn_x','spawn_y'):
        if getattr(args,key) is not None:command.append(key+':='+str(getattr(args,key)))
    (out/'invocation.json').write_text(json.dumps(dict(command=command,arguments=vars(args)),indent=2,default=str))
    source_hash=hashlib.sha256()
    for path in sorted((root/'src').rglob('*')):
        if path.is_file() and path.suffix in ('.py','.cpp','.hpp','.yaml','.sdf','.world'):
            source_hash.update(str(path.relative_to(root)).encode());source_hash.update(path.read_bytes())
    (out/'source.sha256').write_text(source_hash.hexdigest()+'\n')
    mission=None;evaluation=None;terminal_at=None
    with (out/'console.log').open('w') as log:
        start=time.monotonic()
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        recorder=None
        bag_log=None
        obstacle=None
        if args.dynamic_obstacle:
            obstacle=subprocess.Popen(['python3',str(root/'tools/live_obstacle.py'),'--output',str(out/'dynamic_obstacle.json')],
                stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        if args.record:
            bag_log=(out/'bag.log').open('w')
            recorder=subprocess.Popen(['ros2','bag','record','-o',str(out/'telemetry'),
                '/clock','/scan_raw','/scan','/map','/odom','/tf','/tf_static',
                '/cmd_vel','/mission/cmd_vel','/sim/cmd_vel','/mission/state',
                '/safety/status','/motors/status','/mission/planned_path',
                '/mission/shortest_return_path','/mission/target','/mission/frontiers',
                '/mission/home','/mission/home_pose','/evaluation/ground_truth','/evaluation/contacts','/wheels/setpoints'],
                stdout=bag_log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        reason='trial deadline'
        try:
            while process.poll() is None and time.monotonic()-start<args.seconds:
                for path in sorted((out/'results').glob('*/mission.json')):
                    try:mission=json.loads(path.read_text())
                    except (OSError,ValueError):continue
                if mission and mission.get('state') in ('ERROR','MISSION_COMPLETE'):
                    if terminal_at is None:terminal_at=time.monotonic()
                    if time.monotonic()-terminal_at>=3.:
                        reason='mission '+mission['state'];break
                time.sleep(.25)
            if process.poll() is not None:reason='launch exited'
        finally:
            if process.poll() is None:
                # ros2 launch forwards SIGINT to its children. Signalling its
                # whole group as well delivers a second interrupt during cleanup.
                os.kill(process.pid,signal.SIGINT)
                try:process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    try:process.wait(timeout=4)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            if recorder is not None:
                if recorder.poll() is None:
                    os.killpg(recorder.pid,signal.SIGINT)
                    try:recorder.wait(timeout=8)
                    except subprocess.TimeoutExpired:os.killpg(recorder.pid,signal.SIGKILL);recorder.wait()
                bag_log.close()
            if obstacle is not None and obstacle.poll() is None:
                os.kill(obstacle.pid,signal.SIGINT)
                try:obstacle.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(obstacle.pid,signal.SIGKILL);obstacle.wait()
    try:evaluation=json.loads((out/'results/evaluation.json').read_text())
    except (OSError,ValueError):pass
    console=(out/'console.log').read_text(errors='replace')
    runtime_console=console.split("sending signal 'SIGINT'",1)[0]
    critical_errors=('Unhandled mission error' in runtime_console or
                     'process has died' in runtime_console or
                     'Traceback (most recent call last)' in runtime_console)
    blocked='Operation not permitted' in console and ('socket' in console or 'getifaddrs' in console)
    verified=validate_mission(mission,evaluation)
    from validate_live_plans import audit_trial
    planner_validation=audit_trial(out)
    if verified and not planner_validation['passed']:verified=False
    recording_complete=(not args.record or (recorder.returncode==0 and (out/'telemetry/metadata.yaml').exists()))
    if verified and not recording_complete:verified=False
    if verified and critical_errors:verified=False
    dynamic_evidence=None
    if args.dynamic_obstacle:
        try:dynamic_evidence=json.loads((out/'dynamic_obstacle.json').read_text())
        except (OSError,ValueError):pass
        if verified and not (dynamic_evidence and dynamic_evidence.get('spawned') and dynamic_evidence.get('removed')):verified=False
    usage=resource.getrusage(resource.RUSAGE_CHILDREN)
    summary=dict(test_type='actual ROS/Gazebo launch trial',reason='network interfaces/sockets denied' if blocked else reason,
                 returncode=process.returncode,wall_seconds=time.monotonic()-start,
                 children_cpu_seconds=usage.ru_utime+usage.ru_stime,peak_child_rss_kib=usage.ru_maxrss,
                 criteria=dict(maximum_home_error_m=.10,minimum_reachable_coverage_percent=95.,maximum_collisions=0),
                 network_blocked=blocked,mission=mission,evaluation=evaluation,validation_passed=verified)
    summary['planner_validation']={k:v for k,v in planner_validation.items() if k!='results'}
    summary['recording_complete']=recording_complete
    summary['recorder_returncode']=recorder.returncode if recorder is not None else None
    summary['critical_runtime_errors']=critical_errors
    summary['dynamic_obstacle']=dynamic_evidence
    (out/'launch_result.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(dict(report=str(out),**summary)),flush=True)
    return 0 if verified else 2

if __name__=='__main__':raise SystemExit(main())
