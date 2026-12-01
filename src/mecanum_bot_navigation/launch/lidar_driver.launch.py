"""Vendor-neutral adapter launch; driver identity is deliberately mandatory."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('driver_package',description='Verified ROS 2 LiDAR vendor package'),
        DeclareLaunchArgument('driver_executable',description='Verified driver executable'),
        DeclareLaunchArgument('driver_params',description='Absolute vendor-specific YAML file'),
        DeclareLaunchArgument('driver_scan_topic',default_value='/scan'),
        Node(package=LaunchConfiguration('driver_package'),executable=LaunchConfiguration('driver_executable'),parameters=[LaunchConfiguration('driver_params')],remappings=[(LaunchConfiguration('driver_scan_topic'),'/scan_raw')],output='screen'),
        Node(package='mecanum_bot_navigation',executable='lidar_interface',output='screen')])
