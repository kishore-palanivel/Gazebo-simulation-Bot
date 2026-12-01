#!/usr/bin/env python3
"""Real saved scan/map readiness replay; future TF is explicitly synthetic."""
import importlib.util,json,math,sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mecanum_bot_navigation'))
from rclpy.time import Time
from rclpy.clock import ClockType
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import LaserScan
from mecanum_bot_navigation.command_guard import CommandGuard
from mecanum_bot_navigation.localization_health import PoseMonitor
from mecanum_bot_navigation.lidar import translational_observability
from mecanum_bot_navigation import command_guard as module
out=ROOT/'reports/startup_stall';records=[]
for path in sorted((ROOT/'results/20261201_101425/snapshots').glob('*EXPLORATION.npz')):
 data=np.load(path);metadata=data['scan_metadata'];scan=LaserScan();scan.header.frame_id='laser_frame';scan.header.stamp=Time(seconds=1.).to_msg()
 scan.angle_min=float(metadata[0]);scan.angle_increment=float(metadata[1]);scan.angle_max=scan.angle_min+(len(data['scan_ranges'])-1)*scan.angle_increment;scan.range_min=float(metadata[2]);scan.range_max=float(metadata[3]);scan.ranges=data['scan_ranges'].tolist()
 cmd=Twist();cmd.linear.x=.2
 params=dict(command_timeout=.3,sensor_timeout=1.,footprint_length=.35,footprint_width=.35,clearance=.05,deceleration=.6,mount_x=0.,mount_y=0.,mount_yaw=0.,odom_tf_future_tolerance=.02,slam_tf_future_tolerance=.25)
 def lookup(parent,child,_):
  tf=TransformStamped();tf.header.stamp=Time(seconds=1.2 if parent=='map' else 1.).to_msg();tf.transform.rotation.w=1.;return tf
 outputs=[]
 node=NS(last_command=1.,last_scan=1.,command=cmd,estop=False,scan=scan,p=lambda k:params[k],buffer=NS(lookup_transform=lookup),pose_monitor=PoseMonitor(),correction_monitor=PoseMonitor(),get_clock=lambda:NS(now=lambda:Time(seconds=1.,clock_type=ClockType.ROS_TIME)),pub=NS(publish=outputs.append),status=NS(publish=lambda msg:None),last_status=-math.inf,stop_reason='',get_logger=lambda:NS(warn=lambda msg:None))
 with patch.object(module.time,'monotonic',lambda:1.):CommandGuard.tick(node)
 assert outputs[-1].linear.x==.2 and not node.estop
 records.append(dict(snapshot=path.name,saved_pose=data['current'].tolist(),nearest_range_m=float(np.nanmin(scan.ranges)),invalid_rays=int(np.isnan(scan.ranges).sum()),observability=translational_observability(scan),synthetic_slam_tf_lead_s=.2,guard_velocity_x=outputs[-1].linear.x,guard_reason=node.stop_reason))
result={'scope':'real saved scans; synthetic valid TFs with configured SLAM lead, not replay of recorded TF or a live mission','snapshots':records,'all_clear_commands_permitted':bool(records) and all(r['guard_velocity_x']==.2 for r in records)}
(out/'captured_scan_replay.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
