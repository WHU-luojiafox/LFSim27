# Adapted from rmu_gazebo_simulator (Copyright 2025 Lihan Chen, Apache-2.0).
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):return LaunchConfiguration(name).perform(context)
    world=str(Path(arg('world_sdf_path')).resolve(strict=True))
    # Same Fortress executable as ros_gz_sim, directly launched so shutdown reaches the server.
    command=['ign','gazebo','-r','-v','2']
    if arg('headless').lower()=='true':command.append('-s')
    command.append(world)
    if arg('ign_config_path'):command+=['--gui-config',arg('ign_config_path')]
    server=ExecuteProcess(cmd=command,output='screen')
    actions=[server,RegisterEventHandler(OnProcessExit(target_action=server,
        on_exit=[EmitEvent(event=Shutdown(reason='Gazebo exited'))]))]
    if arg('bridge_clock').lower()=='true':
        actions.append(Node(package='ros_gz_bridge',executable='parameter_bridge',name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('world_sdf_path'),DeclareLaunchArgument('headless',default_value='false'),
        DeclareLaunchArgument('ign_config_path',default_value=''),DeclareLaunchArgument('bridge_clock',default_value='true'),
        OpaqueFunction(function=setup)])
