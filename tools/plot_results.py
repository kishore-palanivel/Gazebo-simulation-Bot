#!/usr/bin/env python3
"""Plot actual reports; distinguish idealized fixtures from ROS/Gazebo trials."""
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
parser=argparse.ArgumentParser();parser.add_argument('reports',nargs='+',type=Path)
parser.add_argument('--out',type=Path,default=Path('performance.png'));args=parser.parse_args()
reports=[json.loads(p.read_text()) for p in args.reports]
fig,axes=plt.subplots(1,3,figsize=(15,4.5));x=np.arange(len(reports));width=.25
for i,(key,label,color) in enumerate([
    ('retrace_distance_m','Retrace reference','#64748b'),
    ('planned_return_distance_m','A* return grid cost','#eab308'),
    ('actual_return_distance_m','Actual return','#a855f7')]):
    axes[0].bar(x+(i-1)*width,[r[key] for r in reports],width,label=label,color=color)
axes[0].set_ylabel('Distance (m)');axes[0].legend(fontsize=8)
axes[1].bar(x,[r['total_mission_s'] for r in reports],color='#0ea5e9');axes[1].set_ylabel('Mission time (s)')
coverage=[r.get('reachable_coverage_percent') for r in reports]
for i,value in enumerate(coverage):
    if value is not None:axes[2].bar(i,value,color='#10b981')
    else:axes[2].text(i,5,'unmeasured',rotation=90,ha='center')
axes[2].set_ylim(0,105);axes[2].set_ylabel('Reachable free-space coverage (%)')
labels=[r.get('world',f'Trial {i+1}').replace('airmouse_','').replace('.world','') for i,r in enumerate(reports)]
for ax in axes:ax.set_xticks(x,labels,rotation=15);ax.grid(axis='y',alpha=.2)
kind='IDEALIZED laser/kinematic regression — NOT Gazebo or SLAM' if all('test_type' in r for r in reports) else 'Recorded mission reports'
fig.suptitle(f'{kind}; HOME reached in {sum(bool(r["success"]) for r in reports)}/{len(reports)} reports')
fig.tight_layout();args.out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(args.out,dpi=180)
