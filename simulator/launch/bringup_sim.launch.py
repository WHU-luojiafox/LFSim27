# Adapted from rmu_gazebo_simulator (Copyright 2025 Lihan Chen, Apache-2.0).
"""Reference composition: world, spawn_robots, referee_system."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    def arg(name):return LaunchConfiguration(name).perform(context)
    package=Path(share('simulator'));config=yaml.safe_load(Path(arg('gz_world_path')).read_text())
    selected=config['world'];robots=config['robots'][selected]
    if len(robots)!=1:raise ValueError('Native sentry navigation currently supports one robot per ROS graph')
    robot=robots[0]
    world=arg('world') or str(package/'resource/worlds'/f'{selected}_world.sdf')
    args={'world':world,'headless':arg('headless'),'publish_tf':arg('publish_tf'),
          'integrated_control':arg('integrated_control'),
          'robot_name':arg('robot_name') or robot['name'],'robot_color':arg('robot_color') or robot['color']}
    if args['robot_color'] not in ('red','blue'):raise ValueError('robot_color must be red or blue')
    for key,field in [('x','x_pose'),('y','y_pose'),('z','z_pose'),('yaw','yaw')]:args[key]=arg(key) or str(robot[field])
    model_defaults={'model_config':str(Path(share('description'))/'config/lfsentry_omni.yaml'),
                    'drive_config':str(package/'config/omni_drive.yaml'),
                    'base_params':str(package/'config/base_params.yaml')}
    for key in ('model_config','model_sdf','robot_urdf','drive_config','base_params'):
        args[key]=arg(key) or robot.get(key,'') or model_defaults.get(key,'')
    actions=[]
    def include(name,values):return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch'/name)),launch_arguments=values.items())
    if arg('start_gazebo').lower()=='true':
        actions.append(include('gazebo.launch.py',{'world_sdf_path':world,'headless':arg('headless'),'bridge_clock':arg('bridge_clock')}))
    elif arg('bridge_clock').lower()=='true':
        from launch_ros.actions import Node
        actions.append(Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']))
    actions.append(include('spawn_robots.launch.py',args))
    if arg('start_referee').lower()=='true':actions.append(include('referee_system.launch.py',{'robot_color':args['robot_color']}))
    return actions


def generate_launch_description():
    defaults={'gz_world_path':str(Path(share('simulator'))/'config/gz_world.yaml'),'world':'','headless':'false',
              'start_gazebo':'true','bridge_clock':'true','publish_tf':'true','start_referee':'true','integrated_control':'false',
              'robot_name':'','robot_color':'','x':'','y':'','z':'','yaw':'',
              'model_config':'','model_sdf':'','robot_urdf':'','drive_config':'','base_params':''}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=setup)])
