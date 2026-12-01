"""Ground holonomic model -> filtered laser -> RF2O -> SLAM -> original planning."""
import os,yaml,json,tempfile,math
from mecanum_bot_navigation.model import configured_model
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,RegisterEventHandler,EmitEvent,OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def bringup(context):
    share=get_package_share_directory('mecanum_bot_navigation');p=yaml.safe_load(open(LaunchConfiguration('platform_file').perform(context)))
    common={'use_sim_time':True};output_dir=LaunchConfiguration('output_dir').perform(context)
    slam_config=yaml.safe_load(open(os.path.join(share,'config/slam.yaml')))['slam_toolbox']['ros__parameters']
    mode=LaunchConfiguration('mode').perform(context)
    if mode not in ('manual','complete','exploration','shortest_path','return_home'):raise ValueError('Invalid mission mode')
    world=os.path.join(share,'worlds',LaunchConfiguration('maze').perform(context)+'.world')
    metadata=world.replace('.world','.json')
    spawn=json.load(open(metadata)).get('spawn',[1.,1.,.08]) if os.path.exists(metadata) else [1.,1.,.08]
    spawn=list(spawn)
    for index,name in enumerate(('spawn_x','spawn_y')):
        value=LaunchConfiguration(name).perform(context)
        if value:spawn[index]=float(value)
    spawn_yaw=float(LaunchConfiguration('spawn_yaw').perform(context))
    model_file=tempfile.NamedTemporaryFile(mode='w',suffix='.sdf',prefix='mecanum_',delete=False)
    model_file.write(configured_model(os.path.join(share,'config/robot.sdf'),p));model_file.close()
    def node(executable,params=None,**kwargs):return Node(package='mecanum_bot_navigation',executable=executable,parameters=[common]+(params or []),output='screen',**kwargs)
    server=ExecuteProcess(cmd=['gzserver','--verbose',world,'-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so'],output='screen')
    controller=node('mecanum_controller',[{k:p[k] for k in ('wheel_radius','wheelbase','track_width','max_rpm','polarity','footprint_length','footprint_width','mount_x','mount_y','mount_yaw')}])
    guard=node('command_guard',[{k:p[k] for k in ('footprint_length','footprint_width','mount_x','mount_y','mount_yaw')},{'slam_tf_future_tolerance':float(slam_config['transform_timeout'])+.05}])
    lidar=node('lidar_interface',[{k:p[k] for k in ('minimum_range','maximum_range')}])
    odom=Node(package='rf2o_laser_odometry',executable='rf2o_laser_odometry_node',parameters=[common,{'laser_scan_topic':'/scan','odom_topic':'/odom','publish_tf':True,'base_frame_id':'base_link','odom_frame_id':'odom','init_pose_from_topic':'','freq':20.}],output='screen')
    slam=Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',parameters=[os.path.join(share,'config/slam.yaml'),common],output='screen')
    actions=[server,ExecuteProcess(cmd=['gzclient'],condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='gazebo_ros',executable='spawn_entity.py',arguments=['-entity','mecanum_bot','-file',model_file.name,'-x',str(spawn[0]),'-y',str(spawn[1]),'-z','.08','-Y',str(spawn_yaw)],output='screen'),
        Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x',str(p['mount_x']),'--y',str(p['mount_y']),'--z',str(p['mount_z']),'--yaw',str(p['mount_yaw']),'--frame-id','base_link','--child-frame-id','laser_frame'],parameters=[common]),lidar,odom,slam,guard,controller,
        node('mission_evaluator',[{'world':world,'output_dir':output_dir}]),
        Node(package='rviz2',executable='rviz2',arguments=['-d',os.path.join(share,'config/mission.rviz')],parameters=[common],condition=IfCondition(LaunchConfiguration('rviz')))]
    critical=[server,lidar,odom,slam,guard,controller]
    if mode!='manual':
        mission=node('mission_modes',[os.path.join(share,'config/mission.yaml'),{'mission_mode':mode,'output_dir':output_dir,'record_planning_audits':True,'robot_radius':math.hypot(p['footprint_length'],p['footprint_width'])/2}, {k:p[k] for k in ('mount_x','mount_y','mount_yaw','footprint_length','footprint_width')}])
        actions.append(mission);critical.append(mission)
    for process in critical:actions.append(RegisterEventHandler(OnProcessExit(target_action=process,on_exit=[EmitEvent(event=Shutdown(reason='Critical robot process exited'))])))
    return actions

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('output_dir',default_value=os.path.expanduser('~/mecanum_bot_navigation/results')),DeclareLaunchArgument('platform_file',default_value=os.path.join(get_package_share_directory('mecanum_bot_navigation'),'config/simulation.yaml')),DeclareLaunchArgument('maze',default_value='airmouse_practice'),DeclareLaunchArgument('spawn_x',default_value=''),DeclareLaunchArgument('spawn_y',default_value=''),DeclareLaunchArgument('spawn_yaw',default_value='0.0'),DeclareLaunchArgument('mode',default_value='complete'),DeclareLaunchArgument('gui',default_value='false'),DeclareLaunchArgument('rviz',default_value='false'),OpaqueFunction(function=bringup)])
