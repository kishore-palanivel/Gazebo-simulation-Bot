#!/usr/bin/env python3
"""Installed SLAM Toolbox Karto component; synthetic scans, NOT ROS integration."""
import json,math,subprocess,sys,time
from pathlib import Path
import numpy as np
import yaml
from offline_trials import Fixture,ROOT

def main():
 out=ROOT/'reports/slam_component';out.mkdir(exist_ok=True)
 includes=['-I'+str(p) for p in Path('/opt/ros/humble/include').iterdir() if p.is_dir()]
 command=['g++','-O2','-std=c++17',str(ROOT/'tools/karto_replay.cpp'),'-o',str(out/'karto_replay'),'-I/opt/ros/humble/include','-I/usr/include/eigen3',*includes,'-L/opt/ros/humble/lib','-Wl,-rpath,/opt/ros/humble/lib','-lkartoSlamToolbox','-lceres','-lglog','-ltbb','-lrclcpp','-lboost_serialization']
 result=subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True);(out/'build.log').write_text(result.stdout)
 if result.returncode:raise RuntimeError('Karto component compilation failed')
 data=yaml.safe_load((ROOT/'src/mecanum_bot_navigation/config/slam.yaml').read_text())['slam_toolbox']['ros__parameters']
 keys=['use_scan_matching','use_scan_barycenter','minimum_travel_distance','minimum_travel_heading','scan_buffer_size','scan_buffer_maximum_scan_distance','link_match_minimum_response_fine','link_scan_maximum_distance','loop_search_maximum_distance','do_loop_closing','loop_match_minimum_chain_size','loop_match_maximum_variance_coarse','loop_match_minimum_response_coarse','loop_match_minimum_response_fine','correlation_search_space_dimension','correlation_search_space_resolution','correlation_search_space_smear_deviation','loop_search_space_dimension','loop_search_space_resolution','loop_search_space_smear_deviation','distance_variance_penalty','angle_variance_penalty','fine_search_angle_offset','coarse_search_angle_offset','coarse_angle_resolution','minimum_angle_penalty','minimum_distance_penalty','use_response_expansion']
 lines=[f'RosMinimumTimeInterval {data["minimum_time_interval"]}']
 for key in keys:
  value=data[key]
  if key in ('loop_match_maximum_variance_coarse','distance_variance_penalty','angle_variance_penalty'):value=value*value
  lines.append(''.join(p.capitalize() for p in key.split('_'))+' '+str(value).lower())
 (out/'parameters.txt').write_text('\n'.join(lines)+'\n')
 run=json.loads((ROOT/'reports/offline/airmouse_practice.json').read_text());xy=np.asarray(run['trajectory']);truth=np.column_stack([xy,np.zeros(len(xy))])
 # Pose includes holonomic sideways, reverse and diagonal translations. Add pure yaw at home.
 last=truth[-1]
 truth=np.vstack([truth,np.column_stack([np.full(50,last[0]),np.full(50,last[1]),np.linspace(0,.5,50)]),np.column_stack([np.full(50,last[0]),np.full(50,last[1]),np.linspace(.5,0,50)])])
 fixture=Fixture(ROOT/'src/mecanum_bot_navigation/worlds/airmouse_practice.world');fixture.angles=np.linspace(-math.pi,math.pi,360)
 rng=np.random.default_rng(47);bias=np.linspace(0,1,len(truth))[:,None]*np.array([.15,-.1,.015]);odom=truth+bias
 with (out/'scans.txt').open('w') as f:
  for i,(p,o) in enumerate(zip(truth,odom)):
   ranges=np.clip(fixture.observe(p)+rng.normal(0,.005,360),.12,12)
   f.write(' '.join(str(v) for v in [i*.2,*o,*ranges])+'\n')
 np.savez_compressed(out/'input.npz',truth=truth,odometry=odom)
 run=subprocess.run([str(out/'karto_replay'),str(out/'parameters.txt'),str(out/'scans.txt'),str(out/'result.csv')],capture_output=True,text=True)
 (out/'execution.log').write_text(run.stdout+run.stderr)
 if run.returncode:raise RuntimeError('Karto component execution failed')
 poses=np.loadtxt(out/'result.csv.poses',delimiter=',',ndmin=2);indices=np.rint(poses[:,0]/.2).astype(int)
 errors=np.linalg.norm(poses[:,1:3]-truth[indices,:2],axis=1)
 result={'type':'installed Karto matching/graph + standalone Ceres solver; synthetic scans and biased odometry; NOT ROS integration or RF2O','seed':47,'input_scans':len(truth),'accepted_scans':len(poses),'position_rmse_m':float(np.sqrt(np.mean(errors**2))),'final_position_error_m':float(errors[-1]),'max_position_error_m':float(max(errors)),'passed':bool(len(poses)>100 and errors[-1]<.15 and max(errors)<.5)}
 (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
 if not result['passed']:sys.exit(1)
if __name__=='__main__':main()
