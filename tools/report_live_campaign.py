#!/usr/bin/env python3
"""Generate measured CSV/Markdown/charts from finished live trials."""
import csv
import json
from pathlib import Path
import sys


def number(value, fmt='.2f'):
    return format(value,fmt) if isinstance(value,(int,float)) else 'n/a'


def report(folder):
    folder=Path(folder);campaign=json.loads((folder/'campaign.json').read_text());rows=[]
    for run in campaign['results']:
        if not run['report']:continue
        trial=Path(run['report']);summary=json.loads((trial/'launch_result.json').read_text())
        m=summary.get('mission') or {};e=summary.get('evaluation') or {}
        event_files=list(trial.glob('results/*/events.json'))
        events=json.loads(event_files[0].read_text()) if event_files else []
        counts={name:sum(x.get('event')==name for x in events) for name in ('recovery_enter','recovery_clear','motion_timeout','route_invalidated')}
        log=(trial/'console.log').read_text(errors='replace').split("sending signal 'SIGINT'",1)[0]
        critical=any(x in log for x in ('Unhandled mission error','process has died','Traceback (most recent call last)'))
        complete=(trial/'telemetry/metadata.yaml').exists()
        planner=(json.loads((trial/'planner_validation.json').read_text()) if (trial/'planner_validation.json').exists()
                 else dict(plans=0,return_plans=0,passed=False))
        telemetry=(json.loads((trial/'telemetry_summary.json').read_text()) if (trial/'telemetry_summary.json').exists() else {})
        stuck_progress=telemetry.get('stuck_event_progress',[])
        unrecovered=(sum(not s['truth_progress_recovered'] for s in stuck_progress)
                     if len(stuck_progress)==counts['motion_timeout'] else None)
        passed=bool(summary['validation_passed'] and complete and not critical and planner['passed'] and planner['return_plans']>0
                    and counts['recovery_enter']==counts['recovery_clear'] and not m.get('consecutive_recovery_failures')
                    and unrecovered==0)
        rows.append(dict(maze=run['maze'],repeat=run['repeat'],yaw_rad=run['yaw'],passed=passed,
            coverage_percent=e.get('reachable_coverage_percent'),mission_s=m.get('total_mission_s'),
            exploration_s=m.get('exploration_s'),truth_distance_m=(e.get('ground_truth_exploration_distance_m',0)+e.get('ground_truth_return_distance_m',0)),
            estimated_distance_m=m.get('total_distance_m'),planned_return_m=m.get('planned_return_distance_m'),
            home_error_m=e.get('ground_truth_home_error_m'),collisions=e.get('collisions'),
            stuck_events=counts['motion_timeout'],unrecovered_stuck_events=unrecovered,
            recovery_timeout_attempts=log.count('Recovery timed out;'),recovery_entries=counts['recovery_enter'],recovery_clears=counts['recovery_clear'],
            replans=m.get('replans'),route_invalidations=counts['route_invalidated'],astar_total_s=m.get('planning_s'),
            audited_plans=planner['plans'],optimal_and_safe=planner['passed'],critical_runtime_errors=critical,
            recording_complete=complete,mission_cpu_percent=m.get('cpu_utilization_percent'),
            mission_peak_rss_kib=m.get('peak_process_rss_kib'),children_cpu_s=summary.get('children_cpu_seconds'),
            peak_child_rss_kib=summary.get('peak_child_rss_kib'),report=str(trial)))
        wall=telemetry.get('map_wall_accuracy') or {}
        rows[-1].update(map_wall_mean_m=wall.get('mean_distance_m'),map_wall_p95_m=wall.get('p95_distance_m'))
    if not rows:return
    with (folder/'metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    passed=[r for r in rows if r['passed']]
    accepted=len(passed)>=20 and len({r['maze'] for r in passed})>=10 and len(campaign['source_hashes'])==1
    aggregate=dict(acceptance_passed=accepted,completed=len(rows),passed=len(passed),
        distinct_layouts_passed=len({r['maze'] for r in passed}),
        total_collisions=sum(r['collisions'] or 0 for r in rows),
        minimum_coverage_percent=min((r['coverage_percent'] for r in rows if r['coverage_percent'] is not None),default=None),
        maximum_home_error_m=max((r['home_error_m'] for r in rows if r['home_error_m'] is not None),default=None),
        audited_plans=sum(r['audited_plans'] for r in rows),
        all_plans_optimal_and_safe=all(r['optimal_and_safe'] for r in rows),
        recovery_entries=sum(r['recovery_entries'] for r in rows),
        recovery_clears=sum(r['recovery_clears'] for r in rows),stuck_events=sum(r['stuck_events'] for r in rows),
        unrecovered_stuck_events=sum(r['unrecovered_stuck_events'] or 0 for r in rows),
        critical_runtime_errors=sum(r['critical_runtime_errors'] for r in rows))
    (folder/'aggregate.json').write_text(json.dumps(aggregate,indent=2))
    lines=['# Live Gazebo acceptance campaign','',
        f'Status: {"PASS" if accepted else "NOT ACCEPTED"}. {len(passed)}/{len(rows)} finished runs pass the full report checks; '
        f'{len({r["maze"] for r in passed})} distinct passing layouts. Target: 20 passing runs across 10 layouts.','',
        'All listed runs use actual Gazebo, RF2O, SLAM Toolbox and ROS transport. Unit and raycast fixture tests are excluded. '
        'HOME and coverage use timestamp-matched initial SE(2) alignment; truth/contact streams are evaluator inputs only.','',
        '| Maze | Run | Yaw rad | Coverage % | Mission s | Truth m | HOME m | Contacts | Recovery clear/entry | A* audits | Pass |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|']
    for r in rows:
        lines.append(f'| {r["maze"]} | {r["repeat"]+1} | {number(r["yaw_rad"],".3f")} | {number(r["coverage_percent"])} | {number(r["mission_s"])} | {number(r["truth_distance_m"])} | {number(r["home_error_m"],".4f")} | {r["collisions"]} | {r["recovery_clears"]}/{r["recovery_entries"]} | {r["audited_plans"]} | {r["passed"]} |')
    lines += ['', 'Full CPU, memory, timing, stuck/recovery, replanning and per-trial paths are in `metrics.csv`; '
              'captured planning masks and independent Dijkstra comparisons are retained under each trial. '
              'CPU/RAM are measurements on this host, not the Intel UP Squared board. '
              'Coverage is sampled over the evaluator\'s reachable free grid at 0.1 m resolution; it is not a certified continuous-area measure.', '',
              'A* audit optimality refers to the unsmoothed eight-neighbor grid path on its captured footprint/unknown mask. '
              'Tracking routes may use clearance costs, and smoothing may shorten the grid path while retaining collision checks. '
              'The simulator validates planar holonomic motion, not real mecanum roller contact or slip.', '',
              'Runtime-error checks cover execution before intentional launch shutdown. Early campaign runs received duplicate SIGINTs '
              'during cleanup; the runner now signals only the launcher, which forwards one signal to each child. '
              'These cleanup interruptions are distinct from mission runtime faults.', '',
              'See `reports/live_development/ROOT_CAUSE.md` for the reproduced failure and correction. '
              'Read `docs/HARDWARE.md` before physical commissioning.']
    (folder/'REPORT.md').write_text('\n'.join(lines)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
    x=range(len(rows));labels=[r['maze']+f' / {r["repeat"]+1}' for r in rows]
    value=lambda r,k:float('nan') if r[k] is None else r[k]
    axes[0].bar(x,[value(r,'coverage_percent') for r in rows]);axes[0].axhline(95,color='red',linestyle='--');axes[0].set_ylabel('Coverage (%)');axes[0].set_ylim(0,105)
    axes[1].bar(x,[value(r,'home_error_m')*100 for r in rows]);axes[1].axhline(10,color='red',linestyle='--');axes[1].set_ylabel('HOME error (cm)')
    axes[2].bar(x,[value(r,'mission_s') for r in rows]);axes[2].set_ylabel('Mission (s)');axes[2].set_xticks(list(x),labels,rotation=70,ha='right')
    fig.suptitle('Measured live ROS / Gazebo missions');fig.tight_layout();fig.savefig(folder/'metrics.png',dpi=160);plt.close(fig)
    print(json.dumps(aggregate))


if __name__=='__main__':report(sys.argv[1])
