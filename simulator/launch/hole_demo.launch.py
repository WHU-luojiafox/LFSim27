"""Matched Gazebo tunnel + existing map_server/nav_executor_omni stack."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from simulator.demo import generate


def setup(context):
    package=Path(share('simulator'))
    config=yaml.safe_load(Path(LaunchConfiguration('scene_config').perform(context)).read_text())
    directory=tempfile.TemporaryDirectory(prefix='lfsim_hole_'); temp=Path(directory.name)
    world,packed,cloud=generate(config,(package/'resource/worlds/empty_world.sdf').read_text())
    (temp/'world.sdf').write_text(world); (temp/'map.msgpack').write_bytes(packed); (temp/'map.pcd').write_text(cloud)
    args={'world':str(temp/'world.sdf'),'headless':LaunchConfiguration('headless').perform(context)}
    args.update(zip(('x','y','z','yaw'),map(str,config['spawn'])))
    actions=[RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: directory.cleanup() or [])])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch/sim.launch.py')),launch_arguments=args.items())]
    if LaunchConfiguration('navigation').perform(context).lower() == 'true':
        actions += [Node(package='map_server',executable='map_server_node',output='screen',parameters=[
            str(Path(share('map_server'))/'config/params.yaml'),{'use_sim_time':True,
             'global_map.blue_nav_map_filename':str(temp/'map.msgpack'),'global_map.red_nav_map_filename':str(temp/'map.msgpack'),
             'global_map.default_nav_map_filename':str(temp/'map.msgpack'),'global_map.cloud_filename':str(temp/'map.pcd'),
             'global_map.robot_color_wait_timeout':5.0,
             'debug.enable':False}]),
            Node(package='nav_executor_omni',executable='nav_executor_omni_node',output='screen',parameters=[
                *map(str,sorted((Path(share('nav_executor_omni'))/'config').glob('*.yaml'))),{'use_sim_time':True}])]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless',default_value='false'),
        DeclareLaunchArgument('navigation',default_value='true'),
        DeclareLaunchArgument('scene_config',default_value=str(Path(share('simulator'))/'config/hole_demo.yaml')),
        OpaqueFunction(function=setup)])
