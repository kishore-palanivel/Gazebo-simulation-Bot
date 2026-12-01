#!/usr/bin/env python3
"""Read-only original/adapted A* comparison under identical movement rules."""
import sys,math,json,time,importlib.util
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src/mecanum_bot_navigation'));sys.dont_write_bytecode=True
from mecanum_bot_navigation.astar_planner import astar as adapted
spec=importlib.util.spec_from_file_location('original_nidar',Path('/home/kishore/nidar_airmouse_ws/src/nidar_exploration/nidar_exploration/__init__.py'),submodule_search_locations=['/home/kishore/nidar_airmouse_ws/src/nidar_exploration/nidar_exploration'])
module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
from original_nidar.astar_planner import astar as original
rng=np.random.default_rng(218);times=[0.,0.];equivalent=0;reachable=0
for i in range(200):
 grid=np.where(rng.random((30,30))<.12,100,0);grid[0,0]=grid[-1,-1]=0
 results=[]
 for j,planner in enumerate((original,adapted)):
  start=time.perf_counter();results.append(planner(grid,(0,0),(29,29),inflate_radius_cells=0));times[j]+=time.perf_counter()-start
 assert results[0]==results[1],i
 equivalent+=1;reachable+=results[0] is not None
result={'maps':200,'seed':218,'identical_paths':equivalent,'reachable_cases':reachable,'movement':'8-connected, unknown blocked, no corner cutting, identical masks','original_astar_seconds':times[0],'adapted_astar_seconds':times[1],'scope':'same A* implementation preserved; hardware/controller performance is not compared'}
(ROOT/'reports/planner_comparison.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
