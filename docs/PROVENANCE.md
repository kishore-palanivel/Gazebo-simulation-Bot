# Source provenance and preservation

The original is `/home/kishore/nidar_airmouse_ws`. Its source/configuration/world/test inventory is in `reports/source_inventory.json`; all regular-file hashes from before development are in `reports/original_before.json`. `tools/verify_preservation.py` recomputes hashes, detects additions/removals and writes `reports/preservation.json`. Symlink targets were not overwritten. No Git operation was used to commit, push or reset either project.

Copied planning modules are listed in `reports/reuse.json`. `astar_planner`, `grid_utils`, `navigation`, `coverage_priority`, `home_alignment`, `local_costmap`, `mission_policy`, `planning_policy` and `recovery_policy` preserve the existing navigation algorithms. Mission and evaluation adapters were changed only in the new copy. Original regression inputs were copied as independent files, and replay tools import the new package. The legacy camera/survivor implementation and legacy flight/exploration node were excluded. Camera SDK, image/depth conversion, visual odometry, PX4 and MAVLink dependencies are absent.

The original source snapshot of RF2O was copied into `src/rf2o_laser_odometry` with its GPLv3 license. Local changes address holonomic twist, unsafe startup/failed-solve publication and input guarding; review the diff against the untouched original snapshot if desired. The navigation package's original metadata declares MIT; RF2O retains its separate GPLv3 terms. Keep notices/source when redistributing the workspace and assess combined distribution obligations.

Primary interface references checked during implementation:

- [MAPIRlab ROS 2 RF2O source and launch](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/ros2).
- [SLAM Toolbox ROS package overview](https://index.ros.org/r/slam_toolbox/): scan/odometry inputs, map output and map-to-odom transform.
- [ROS 2 Humble installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html).

Meaningful comparison uses identical occupancy masks and movement rules: `reports/planner_comparison.json` records 200 identical original/adapted A* paths. Drone and ground hardware dynamics, altitude clearance, sensor placement and payload performance cannot be equated. Old drone validation logs were reviewed as historical context; none were copied as evidence of a newly executed robot mission.
