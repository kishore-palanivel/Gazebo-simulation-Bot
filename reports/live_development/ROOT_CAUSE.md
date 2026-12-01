# Live root-cause investigation — 2026-12-01 continuation

The former execution blocker is resolved. Interface enumeration and local UDP
binding succeeded; Gazebo starts, `/clock` advances, LiDAR and TF are received,
and truth evaluation confirms actual robot motion. No elevated execution request
was needed under the session's current unrestricted execution policy.

## Reproduced failure

Actual live trial: `reports/live_airmouse_practice/20261201_112343`.
The mission terminated after 98.10 mission seconds on
`Safety interlock: slam_same_stamp_changed`, with zero recorded contacts and
43.50% reachable-area coverage. The retained fault was:

| Quantity | Measurement |
|---|---|
| Frames | map -> odom |
| Current / previous TF stamp | 97.3 s / 97.3 s |
| ROS time at detection | 97.1 s |
| Previous correction pose | (-0.20412, 1.12699, -0.14658) |
| New correction pose | (1.07306, -1.05049, 0.18846) |
| Translation / yaw change | 2.52441 m / 0.33504 rad |

The guard correctly refused a substantial localization change. Treating this
as harmless timestamp noise, increasing tolerances, or automatically releasing
the latch would hide the observed fault.

## Upstream defect established by simultaneous telemetry

Gazebo publishes 360-ray raw scans at about 14.7 Hz and simulation clock messages
at 10 Hz. The previous LiDAR interface required `now >= scan.header.stamp`
inside the receive callback. Because sensor data and clock messages travel on
independent DDS subscriptions, most correct sensor stamps arrived before the
corresponding clock update. In the recorded diagnostic interval, **1,122 of
1,169 raw scans** had a stamp ahead of the preceding received clock. Only **47
filtered scans** reached RF2O over roughly 80 seconds: about **0.59 Hz**, with
1.7 simulated seconds between accepted scans. This is not a failing ray sensor.

The same bag records alternating scan timeouts and odometry timeouts while
ground truth and nonzero commands establish physical movement. Thus scan-based
odometry and SLAM were supplied a drastically decimated stream while the robot
moved, rather than the configured sensor rate. There were **zero recorded clock
reversals**. The launch assigns odom->base to RF2O and map->odom to SLAM Toolbox;
the planar Gazebo plugin has odometry TF disabled. `/cmd_vel` inspection found
exactly one publisher, `command_guard`, and one motor-controller subscriber.
Two TF publisher endpoints can belong to SLAM's graph/visualization machinery;
endpoint count alone is not evidence of conflicting owners of map->odom.

SLAM Toolbox publishes its latest correction on a periodic thread with the
last scan timestamp plus transform timeout. Thus a correction and broadcast
stamp need not advance together. This explains why the failing correction
appeared at an unchanged stamp; it does not make a 2.52 m correction acceptable.
See the [Humble implementation](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp),
`publishTransformLoop` and `setTransformFromPoses`.

## Correction

The LiDAR interface now validates scan geometry/data, holds a bounded queue of
scans briefly ahead of the received clock, and publishes only once ROS time
actually reaches their original timestamp. It does not restamp scans or publish
future scans. Excessively future, stale or invalid data are rejected; pending
scans expire using a steady clock, including during simulation pauses. The
default maximum wait is 0.2 seconds and the queue holds at most 16 samples.
Publication is retried on both sensor arrival and the interface timer.

No pose guard thresholds, collision margins, footprint dimensions, controller
limits, frontier parameters or SLAM matching parameters were loosened for this
fix. Genuine jumps still latch a stop; small permitted map corrections continue
through the existing bounded monitor. New tests cover clock/message ordering,
original stamp preservation, paused-clock expiry and rejection of invalid,
stale and excessively future scans.

## Measured before/after evidence

After changing the interface, live trial `20261201_112720` delivered **14.69 Hz
filtered scans**, matching **14.69 Hz raw scans**; RF2O published about **10.07
Hz**. The diagnostic interval's largest same-stamp map correction was **0.1133
m**, and no scan/odometry timeout was reported after readiness in that interval.
Odometry position RMSE against independently aligned Gazebo truth decreased
from **0.1184 m** in the failed trial's recorded interval to **0.0480 m** in the
corrected interval. These are interval measurements, not identically traversed
trajectories or a statistical accuracy estimate.

The corrected live mission finished exploration and returned HOME:

| Outcome | Measurement |
|---|---|
| Terminal state / success | MISSION_COMPLETE / true |
| Exploration time | 282.28 s |
| Total mission time at terminal report | 348.21 s |
| Reachable-area coverage | 100.0% |
| Contact episodes | 0 |
| Ground-truth exploration / return distance | 66.63 m / 14.20 m |
| Truth HOME position error | 0.02886 m |
| Planner calls / total planning CPU-wall interval | 54 / 0.5678 s |
| Recovery entries | 10 |
| Final consecutive recovery failures | 0 |
| Final TF fault latch | false |

This before/after live result establishes the scan-order defect and supports it
as the cause of the reproduced localization failure. It does not prove that
every possible SLAM failure is eliminated. The larger independent live campaign
is recorded separately, and hardware remains unvalidated.

## Evidence limitations and corrections to the test tooling

The initial diagnostic bag writers aborted on SQLite lock errors when an
analysis query held their database open during recording. Their telemetry
summaries cover partial intervals, while terminal mission and evaluator JSONs
and the latched fault snapshot retain the reported outcomes. This recording
failure is not hidden or counted as complete telemetry. Campaign bag databases
are inspected only after recording stops. The runner now checks recorder exit
status and metadata completion before accepting a recorded trial.

The evaluator now receives a durable stamped `/mission/home_pose` and pairs it
with truth at that time, within 0.05 s. The full SE(2) mapping between those HOME
poses aligns coverage for varied initial headings and positions. It no longer
uses a zero-yaw assumption or the first boot-time truth pose as HOME. No
evaluation truth feeds navigation, localization or mapping.

Live planning audit artifacts retain each successful plan's hard free mask,
unweighted shortest path, tracking path and fractional-grid smoothed route.
`tools/validate_live_plans.py` compares unweighted costs to an independent
Dijkstra search with the same diagonal corner rules and checks paths against
their captured masks. Unit regressions also exercise coordinate origins,
rotations, inflation, smoothing, mecanum motion and recovery behavior.

## Subsequent live recovery defects

An additional temporary-obstacle trial, `live_robot_obstacles/20261201_114244_dynamic_live`,
stopped safely without collision but did not complete. Its saved event sequence
established two further defects:

1. A frontier was abandoned at 41.35 s after repeated blockage. Six map
   confirmations then triggered incomplete return at 47.63 s, although its
   temporary 20-second blacklist had not expired. A temporarily unavailable
   target was being treated as evidence for completion. The mission now waits
   for outstanding cooldowns when residual candidates remain, resets completion
   confirmations, and tries eligible frontiers again. This is a deliberate
   bounded wait, not failed commanded motion; the whole-mission deadline and
   retry accounting remain active.
2. The injected obstacle disconnected HOME at 50.75 s. The mission selected a
   safe observation approach, then stopped at 62.81 s because a secondary
   12-second motion timeout overrode the connectivity routine's existing
   120-second deadline. The obstacle was scheduled to disappear after 20 s.
   Connectivity recovery now uses its original absolute deadline, configurable
   as `connectivity_timeout`, while continuing to check sensors/localization and
   hold zero output if no safe approach exists. Observation dwell and complete
   temporary blockage do not trip the movement watchdog; the absolute deadline
   still terminates a persistent obstruction. No clearance or sensor interlock
   is disabled to regain connectivity.

At that intermediate checkpoint, both packages rebuilt and **210 tests** passed,
including safe waiting past 20 seconds, failure at the unchanged absolute
deadline, observation dwell and blacklist expiry. Those earlier campaign runs
and manually interrupted trials are retained but excluded from final acceptance.

## RViz execution evidence

RViz was launched against the live ROS graph with simulation time enabled. Two
captured rendered frames (`rviz_verified_0.png`, `rviz_verified_1.png`) show map,
trajectory and robot pose updates with Global Status OK at approximately
20–31 displayed frames/s. Its first map message emits the known upstream
[indexed-image shader warning](https://github.com/ros2/rviz/issues/463);
the captured viewport continues updating, so this is not treated as a render
freeze or navigation fault. Initial cached scan messages can be dropped while
the viewer's TF cache fills.

The main desktop's composited-window capture returned black images, so visual
verification used an isolated, authenticated virtual X display. The Ubuntu
Xvfb package was downloaded and extracted **inside the workspace**; no system
package or desktop/security configuration was modified. The temporary display
and RViz processes were stopped after capture. The regular mission launch
continues to use the user's desktop and existing RViz installation.

## Second live exploration failure: clearance tier hid actionable frontiers

After the earlier frontier-memory change, rotated run
`reports/live_robot_obstacles/20261201_150935_campaign_r1_d81` safely returned
HOME with zero contacts, but correctly reported an incomplete mission: only
35.08% evaluator coverage, despite a false completion check of the frontier
selector. Its event log had five completed observation poses, no remaining
eligible targets, and **15,175 unknown cells** in the optimistic reachable
component. Unit success or a safe HOME return would not make this a mission
pass.

I replayed the closed bag's map at the completion decision using the exact
world-to-grid origin, occupancy data, robot radius, unknown keepout, safety
tiers and saved observation history. The nominal **0.3475 m** planning-clearance
mask remained connected to HOME but had zero eligible standard frontiers after
observation-memory filtering. The next already-configured **0.3175 m** tier was
also HOME-connected and exposed **13 eligible frontiers**. The code only
selected a narrower tier when HOME connectivity failed; therefore it stranded
the robot's exploration policy while the return path remained available. The
completion proof also intentionally errs toward unexplored space by treating
unknown cells as potentially passable, so this mismatch correctly rejected
completion rather than concealing residual unknown area.

The mission now evaluates lower tiers only when neither the current tier nor
the finer existing completion probe yields a frontier. It selects the widest
prevalidated tier that both (a) keeps start and HOME connected and (b) contains
an eligible target under the same A*, observation-memory and frontier checks.
The tiers are existing configurations: footprint circumscribed radius plus
nominal margin, a 3 cm reduction when permitted, and footprint radius plus the
configured 5 cm minimum margin. Occupied and unknown inflation, collision
checking, all-direction LiDAR speed limits and safety interlocks remain active.
No margin, footprint, guard threshold or timeout was loosened. The selection
holds the chosen tier while the target is reached, and the mission still reports
incomplete and returns safely if no tier offers a target.

The exact captured map and completed-viewpoint signatures are retained as
`src/mecanum_bot_navigation/test/data/frontier_clearance_obstacle_repro.npz`.
The regression asserts 0 targets at 0.3475 m, 13 at 0.3175 m, and rejection of
any tier disconnected from HOME. The rotated obstacle maze then completed on
the final source with 100% coverage, zero contacts, 3.28 cm HOME error, and 52
passing A* audits. Additional rotated obstacle trials passed in the acceptance
campaign. A separate U-shaped obstacle with a narrow, robot-inaccessible window
completed at 100% evaluator reachable-space coverage without attempting to
drive through the opening.

## Final live acceptance campaign

`reports/live_campaign/20261201_152545` is the final-source campaign. It
contains **20/20** completed live Gazebo missions over **10 distinct layouts**;
the second run of each layout began at 90 degrees yaw and a different start x.
All runs have one source hash, complete closed bags, zero contacts, 100%
evaluator-reachable coverage, successful HOME return and passing independent
planner audits. Across the campaign: maximum truth HOME error **0.0345 m**,
848 collision-safe and optimal A* plan audits, **165/165** recovery entry/clear
pairs, zero motion-progress timeout events, zero unrecovered stuck events, and
zero critical ROS runtime errors. Recovery entries are real measured recovery
activity and are not reported as zero; all cleared and missions resumed.

The 20 bags averaged 14.69 Hz filtered LiDAR (minimum 14.68 Hz) and 10.07 Hz
RF2O odometry (minimum 10.02 Hz), with zero simulation-clock reversals. About
96% of raw scan messages arrived before the latest independently transported
clock update; the bounded scan queue preserved them until ROS time reached
their original stamps. Maximum observed map-to-odom translation change was
0.182 m, below the configured 0.30 m same-stamp correction allowance. No such
allowance was increased for this campaign. A rasterized wall comparison at
5 cm gives a mean of per-run mean occupied-cell distances of 1.53 cm and a
worst per-run 95th percentile of 10 cm; this is a simulation map alignment
measure, not a continuous mapping-error guarantee.

The detailed per-run table and limitations are in
`reports/live_campaign/20261201_152545/REPORT.md`; `metrics.csv`, `metrics.png`,
all launch/evaluator JSON, closed bags and captured path masks are adjacent or
under the corresponding `reports/live_*` trial directories. The 222-test
JUnit run and final two-package build logs are in
`reports/live_development/tiered_frontier_tests.log` and
`reports/live_development/tiered_frontier_build.log`. The validated desktop
command is `./tools/run_mission.sh`. Gazebo's model is planar holonomic and
does not simulate roller contact/slip. No motor was activated; UP Squared,
physical LiDAR and motor-driver commissioning remain unvalidated.

An additional final-source dynamic-route-obstruction trial, separate from the
20-run acceptance count, spawned a 0.3 m obstacle 1.41 m ahead of the robot at
117.6 s and deleted it at 138.0 s. The mission logged two goal abandons and
19 recoveries, all recovered, then completed 100% reachable coverage with zero
contacts and 2.97 cm evaluator HOME error. Its 69 A* audits passed and the
recorder closed successfully. This verifies the injected simulation obstacle
was inserted and removed; it does not validate real-world dynamic-obstacle
sensing.
