#!/usr/bin/env python3
"""Bounded live Gazebo acceptance campaign, isolated DDS domains/masters.

Run after sourcing ROS and install/setup.bash. Stops scheduling on a failed
trial; it never counts unit tests or fixture missions toward live acceptance.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
MAZES=['airmouse_practice','airmouse_deadends','airmouse_loops','robot_narrow','robot_obstacles',
       'acceptance_seed_101','acceptance_seed_202','acceptance_seed_303','acceptance_seed_404','acceptance_seed_505']


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--jobs',type=int,default=2,choices=(1,2,3,4))
    parser.add_argument('--seconds',type=float,default=1200.)
    args=parser.parse_args()
    out=ROOT/'reports/live_campaign'/datetime.now().strftime('%Y%m%d_%H%M%S');out.mkdir(parents=True)
    pending=[dict(maze=maze,repeat=repeat,yaw=(0. if repeat==0 else 1.5707963267948966),
                  x=(1. if repeat==0 else 1.1),y=1.) for repeat in range(2) for maze in MAZES]
    results=[];active={};available=list(range(80,80+args.jobs));failed=False

    def run(case,domain):
        label=f'campaign_r{case["repeat"]}_d{domain}'
        command=[sys.executable,str(ROOT/'tools/run_live_trial.py'),'--maze',case['maze'],
                 '--seconds',str(args.seconds),'--record','--domain-id',str(domain),'--label',label,
                 '--spawn-yaw',str(case['yaw']),'--spawn-x',str(case['x']),'--spawn-y',str(case['y'])]
        with (out/f'{case["maze"]}_{case["repeat"]}.log').open('w') as log:
            try:
                result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=args.seconds+90)
                exit_code=result.returncode
            except subprocess.TimeoutExpired:exit_code=124
        trial_dirs=sorted((ROOT/'reports'/('live_'+case['maze'])).glob('*_'+label))
        summary=None;trial=trial_dirs[-1] if trial_dirs else None
        if trial and (trial/'launch_result.json').exists():summary=json.loads((trial/'launch_result.json').read_text())
        return dict(**case,domain=domain,exit_code=exit_code,report=str(trial) if trial else None,
                    passed=bool(exit_code==0 and summary and summary['validation_passed']),summary=summary)

    def save():
        passed=[r for r in results if r['passed']]
        hashes={Path(r['report'],'source.sha256').read_text().strip() for r in results if r['report']}
        report=dict(test_type='live ROS/Gazebo campaign',required_runs=20,required_layouts=10,
            completed_runs=len(results),passed_runs=len(passed),layouts_passed=len({r['maze'] for r in passed}),
            source_hashes=sorted(hashes),campaign_passed=len(passed)>=20 and len({r['maze'] for r in passed})>=10 and len(hashes)==1,
            halted_on_failure=failed,results=results)
        (out/'campaign.json').write_text(json.dumps(report,indent=2))

    print(str(out),flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        while pending or active:
            while pending and available and not failed:
                case=pending.pop(0);domain=available.pop(0)
                print('START',case,domain,flush=True);active[pool.submit(run,case,domain)]=domain
            if not active:break
            done,_=wait(active,timeout=30,return_when=FIRST_COMPLETED)
            for future in done:
                domain=active.pop(future);available.append(domain)
                result=future.result();results.append(result)
                if not result['passed']:failed=True
                save();print('FINISH',result['maze'],result['repeat'],'PASS' if result['passed'] else 'FAIL',result['report'],flush=True)
    save()
    print('REPORT',out/'campaign.json',flush=True)
    return 0 if not failed and len(results)==20 else 2


if __name__=='__main__':raise SystemExit(main())
