#!/usr/bin/env python3
"""Audit masks and paths captured from actual live planning calls."""
import heapq
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mecanum_bot_navigation'))
from mecanum_bot_navigation.navigation import segment_clear


def reference_cost(free,start,goal):
    queue=[(0.,start)];costs={start:0.}
    while queue:
        cost,cell=heapq.heappop(queue)
        if cost!=costs[cell]:continue
        if cell==goal:return cost
        r,c=cell
        for dr,dc in ((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)):
            nr,nc=r+dr,c+dc
            if not (0<=nr<free.shape[0] and 0<=nc<free.shape[1]) or not free[nr,nc]:continue
            if dr and dc and (not free[r+dr,c] or not free[r,c+dc]):continue
            new=cost+math.hypot(dr,dc);next_cell=(nr,nc)
            if new<costs.get(next_cell,math.inf):
                costs[next_cell]=new;heapq.heappush(queue,(new,next_cell))
    return math.inf


def audit_trial(trial):
    trial=Path(trial);results=[]
    for path in sorted(trial.glob('results/*/planning_audits/*.npz')):
        with np.load(path) as data:
            free=data['free'];shortest=data['shortest'];tracking=data['tracking'];route=data['route']
            start,goal=tuple(shortest[0]),tuple(shortest[-1])
            expected=reference_cost(free,start,goal)
            cost=sum(math.dist(a,b) for a,b in zip(shortest,shortest[1:]))
            optimum=math.isclose(cost,expected,rel_tol=1e-9,abs_tol=1e-9)
            paths_safe=all(all(free[tuple(cell)] for cell in cells) and
                all(max(abs(a-b))<=1 and segment_clear(free,a+.5,b+.5)
                    for a,b in zip(cells,cells[1:])) for cells in (shortest,tracking))
            smooth_safe=all(segment_clear(free,a,b) for a,b in zip(route,route[1:]))
            results.append(dict(file=str(path.relative_to(trial)),optimal=optimum,
                grid_paths_safe=bool(paths_safe),smoothed_route_safe=bool(smooth_safe),
                astar_cost_m=cost*float(data['resolution']),
                dijkstra_cost_m=expected*float(data['resolution']),returning=bool(data['returning'])))
    report=dict(plans=len(results),return_plans=sum(r['returning'] for r in results),
        passed=bool(results) and all(r['optimal'] and r['grid_paths_safe'] and r['smoothed_route_safe'] for r in results),results=results)
    (trial/'planner_validation.json').write_text(json.dumps(report,indent=2))
    return report


if __name__=='__main__':
    for trial in sys.argv[1:]:
        report=audit_trial(trial);print(trial,report['plans'],report['passed'])
