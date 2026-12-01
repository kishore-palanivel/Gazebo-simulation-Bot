#!/usr/bin/env python3
"""Summarize retained desktop evidence, fault regressions and callback trials."""
import csv,json,xml.etree.ElementTree as ET
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'reports/startup_stall'

def records(name):
    return [json.loads(line) for line in (OUT/name).read_text().splitlines() if line.startswith('{')]

def main():
    runs=records('callback_final.log')
    dynamic=records('callback_dynamic.log')
    if len(runs)!=5 or len(dynamic)!=1:raise RuntimeError('Full callback trial set is still incomplete')
    all_runs=runs+dynamic
    before=records('callback_before.log')[0]
    faults={name:records('callback_'+name+'.log')[0] for name in ('estop','communication','scan_loss')}
    original=json.loads((ROOT/'results/20261201_101425/mission.json').read_text())
    truth=json.loads((ROOT/'results/evaluation.json').read_text())
    # Root evaluation is the preserved desktop result; retain its exact file too.
    (OUT/'captured_desktop_mission.json').write_text(json.dumps(original,indent=2))
    (OUT/'captured_desktop_evaluation.json').write_text(json.dumps(truth,indent=2))
    tree=ET.parse(OUT/'tests.xml').getroot();suite=tree.find('testsuite') if tree.tag=='testsuites' else tree
    passed=all(r['success'] and r['collisions']==0 and r['coverage_percent']>=99 and r['truth_home_error_m']<.12 for r in all_runs)
    fault_safe=all(r['state']=='ERROR' and r['final_actuation_zero'] and r['collisions']==0 for r in faults.values())
    summary=dict(unit_tests=int(suite.get('tests')),failures=int(suite.get('failures')),errors=int(suite.get('errors')),
                 normal_callback_trials=len(all_runs),normal_trials_passed=sum(bool(r['success']) for r in all_runs),
                 all_callback_trials_passed=passed,all_fault_trials_stopped_safely=fault_safe,
                 original_desktop_state=original['state'],original_desktop_truth_distance_m=truth['ground_truth_exploration_distance_m'],
                 live_ros_slam_verification=False,live_blocker='network interfaces and sockets denied',physical_motors_enabled=False)
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2))
    fields=['maze','success','coverage_percent','simulated_seconds','truth_distance_m','truth_home_error_m','collisions','plans','range_noise_stddev_m','dynamic_obstacle_injected','route_invalidations']
    with (OUT/'performance.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(all_runs)
    lines=['# Startup-stall diagnosis and trial results','',
      'The desktop run shown in the screenshot is `results/20261201_101425`. It ended in ERROR after 109.86 seconds with repeated lack of measured progress. Ground-truth evaluation recorded 0.514 m exploration travel, 8.34% reachable coverage, and zero contact episodes. The planner continued producing known-free paths; saved scans have no invalid rays and ample local clearance. Original desktop logs/snapshots remain intact.','',
      '## Confirmed defects and corrections','',
      '1. **SLAM TF timing incompatibility.** The guard rejected any negative TF age. SLAM Toolbox intentionally publishes `map -> odom` at `scan_timestamp + transform_timeout` ([Humble source](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)). With the configured 0.2 s advance, valid localization could therefore inhibit motor commands. The simulation launcher now derives a bounded tolerance from the SLAM configuration (0.25 s here); odometry has its own 0.02 s allowance. Sensor timestamps are still checked independently, and excessively future/stale transforms are rejected. The old timing policy reproduces zero travel in the same callback pipeline; the corrected policy permits full exploration.','',
      '2. **Brittle repeated-TF comparison.** Bit-exact pose equality at an identical stamp could latch an E-stop on floating-point noise. Only tiny (1e-6 m/rad) differences are now tolerated. Real jumps and material same-stamp changes still latch a stop; time reversal stops output.','',
      '3. **Premature exploration completion.** The obstruction-maze callback trial initially returned after 36.13% coverage. The inherited 0.3 m minimum viewpoint approach, combined with 0.14 m arrival tolerance, could eliminate needed small movements near a doorway. Before accepting frontier exhaustion, the robot now reuses the same frontier selector and safe masks with a 0.12 m minimum approach and 0.9 m projection radius, including small clusters. Ground arrival/waypoint tolerances are 0.06/0.04 m. No unknown/obstacle mask or footprint clearance is relaxed. The obstruction-maze retry reached full fixture coverage.','',
      '4. **Missing stop diagnostics and repeated retries after fatal faults.** `/safety/status` now reports command/scan/TF ages and precise interlock reasons; `/motors/status` reports controller status. Mission JSON/status includes both. Latched E-stop/localization faults and motor communication failures now terminate the mission explicitly instead of burning frontier retry attempts. A stale cached scan is labeled `scan_timeout`, rather than `ready`.','',
      '5. **Display and trial reporting.** RViz follows `base_link`, shows the rectangular robot at its actual heading, and removes the inherited drone label. The desktop launcher retains console output. The bounded live runner isolates result directories, checks mission/evaluation telemetry rather than launch exit code, and preserves failed runs. Callback validation requires coverage and HOME accuracy, rather than treating MISSION_COMPLETE alone as a pass. A NumPy boolean serialization defect in the new test harness was corrected and the affected trials rerun.','',
      'The old run did not record safety-gate TF samples or stop reasons, so the historical evidence cannot prove that one timing condition was its exclusive cause. The defects above are independently reproduced; current telemetry is designed to identify any remaining live failure precisely.','',
      '## Executed validation','',
      f"{summary['unit_tests']} unit/regression tests, {summary['failures']} failures and {summary['errors']} errors. Both ROS packages build; colcon also executes the suite. `before_regressions.log` retains the two initially failing guard regressions. `captured_scan_replay.json` replays four real saved scans with explicitly synthetic valid TFs and verifies clear commands pass. This is not recorded-TF replay.",'',
      'The following trials execute the production node constructors, timers and callbacks for the LiDAR interface, full mission manager, command guard and mecanum controller. They include body x/y/yaw actuation, independent sensor/command clocks, noisy scans and SLAM-style advanced TF stamps. Transport is in-process, localization is exact and mapping is a raycast fixture. **They do not run DDS, RF2O, SLAM Toolbox or Gazebo contact/slip physics.** Each trial retains mission/map/path/trajectory artifacts.','',
      '| Maze | Fixture coverage % | Simulated s | Truth distance m | HOME error m | Collisions | Passed |',
      '|---|---:|---:|---:|---:|---:|---|']
    for r in all_runs:
        name=r['maze']+(' + dynamic obstacle' if r.get('dynamic_obstacle_injected') else '')
        lines.append(f"| {name} | {r['coverage_percent']:.2f} | {r['simulated_seconds']:.2f} | {r['truth_distance_m']:.2f} | {r['truth_home_error_m']:.4f} | {r['collisions']} | {r['success']} |")
    lines+=['',f"All normal trials use 0.01 m range-noise standard deviation. The timing-policy baseline travelled {before['truth_distance_m']:.3f} m over {before['simulated_seconds']:.1f} simulated seconds and reported `{before['guard_stop_reason']}`. Initial failed/partial trials are retained in `callback_initial.log` and `obstacle_retry_serialize_error.log`; they are not counted as successful final trials.",'',
      '| Injected fault | Mission state | Last nonzero actuation (s) | Final command zero | Diagnostic |','|---|---|---:|---|---|']
    for name,r in faults.items():
        lines.append(f"| {name} at 20 s | {r['state']} | {r['last_nonzero_actuation_s']:.2f} | {r['final_actuation_zero']} | {r['reason']} |")
    lines+=['','E-stop and communication loss disable actuation at the injected event; sensor silence stops within the configured one-second timeout. Intended fault stops are safety-test passes, not successful missions.','',
      '## Live verification still required','',
      'A fresh ROS/Gazebo launch was attempted after the changes. This assistant session again denied interface enumeration and socket creation; the live trial exited without scans, maps or mission telemetry. See `live_attempt.log`. No repaired live SLAM or hardware performance is claimed. Historical desktop results are kept separate from the callback results above. Physical motors remain disabled.','',
      'Stop the previous launch with Ctrl+C, wait for it to exit, then restart (existing processes cannot load edited Python automatically):','',
      '```bash','env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 bash --noprofile --norc','source /opt/ros/humble/setup.bash','cd ~/mecanum_bot_navigation','colcon build --symlink-install','source install/setup.bash','./tools/run_mission.sh','```','',
      'For an automatically evaluated desktop trial, use this instead of the last command:','',
      '```bash','python3 tools/run_live_trial.py --seconds 900 --maze airmouse_practice --gui --rviz','```','',
      'Result directories are timestamped under `reports/live_airmouse_practice/`. Validation requires terminal mission success, received truth/contact streams, zero recorded collisions, at least 99% approximate reachable coverage and truth HOME error under 0.12 m; no GUI display or launch exit code is treated as proof of success.','',
      'Inspect `/mission/state`, `/safety/status` and `/motors/status` if movement stops. The reason is retained in mission JSON and console logs. The original drone preservation check is in `reports/preservation.json`; no drone source or dependencies were modified.']
    (OUT/'DIAGNOSIS.md').write_text('\n'.join(lines)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(12,4.5))
    names=[r['maze'].replace('airmouse_','').replace('robot_','')+(' dynamic' if r.get('dynamic_obstacle_injected') else '') for r in all_runs]
    axes[0].bar(names,[r['coverage_percent'] for r in all_runs]);axes[0].set_ylabel('Callback fixture reachable coverage (%)');axes[0].set_ylim(0,110)
    axes[1].bar(names,[100*r['truth_home_error_m'] for r in all_runs]);axes[1].set_ylabel('Callback fixture HOME error (cm)')
    for ax in axes:ax.tick_params(axis='x',rotation=40)
    fig.suptitle('Production callbacks + exact localization/raycast map; NOT live SLAM/Gazebo');fig.tight_layout();fig.savefig(OUT/'performance.png',dpi=150);plt.close(fig)
    print(json.dumps(summary))
    return 0 if passed and fault_safe and not summary['failures'] and not summary['errors'] else 1

if __name__=='__main__':raise SystemExit(main())
