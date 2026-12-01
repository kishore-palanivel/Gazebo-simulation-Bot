"""Exactly one odom TF publisher: selected sensor source, or optional IMU EKF."""
import os,yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def setup(context):
    share=get_package_share_directory('mecanum_bot_navigation');source=LaunchConfiguration('source').perform(context)
    use_imu=LaunchConfiguration('use_imu').perform(context).lower()=='true'
    sim=LaunchConfiguration('use_sim_time').perform(context).lower()=='true'
    params={'use_sim_time':sim,'publish_tf':not use_imu};remaps=[('/odom','/odometry/input')] if use_imu else []
    if source=='rf2o':
        params.update(laser_scan_topic='/scan',odom_topic='/odometry/input' if use_imu else '/odom',base_frame_id='base_link',odom_frame_id='odom',init_pose_from_topic='',freq=20.)
        nodes=[Node(package='rf2o_laser_odometry',executable='rf2o_laser_odometry_node',parameters=[params])]
    elif source=='wheels':
        geometry=yaml.safe_load(open(LaunchConfiguration('geometry_file').perform(context)))
        params.update({k:geometry[k] for k in ('wheel_radius','wheelbase','track_width','max_rpm','polarity')})
        nodes=[Node(package='mecanum_bot_navigation',executable='wheel_odometry',parameters=[params],remappings=remaps)]
    else:raise ValueError('source must be rf2o or wheels; commands are never odometry')
    if use_imu:
        get_package_share_directory('robot_localization') # actionable missing-package error
        nodes.append(Node(package='robot_localization',executable='ekf_node',name='ekf_filter_node',parameters=[os.path.join(share,'config/imu_fusion.template.yaml'),{'use_sim_time':sim}],remappings=[('/odometry/filtered','/odom')]))
    return nodes

def generate_launch_description():return LaunchDescription([DeclareLaunchArgument('source',default_value='rf2o'),DeclareLaunchArgument('use_imu',default_value='false'),DeclareLaunchArgument('use_sim_time',default_value='false'),DeclareLaunchArgument('geometry_file',default_value=os.path.join(get_package_share_directory('mecanum_bot_navigation'),'config/simulation.yaml')),OpaqueFunction(function=setup)])
