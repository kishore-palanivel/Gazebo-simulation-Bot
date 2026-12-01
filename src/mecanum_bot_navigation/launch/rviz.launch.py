from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():return LaunchDescription([Node(package='rviz2',executable='rviz2',arguments=['-d',os.path.join(get_package_share_directory('mecanum_bot_navigation'),'config/mission.rviz')])])
