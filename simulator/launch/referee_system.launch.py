"""Native single-robot referee stub, separated as in rmu_gazebo_simulator."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def setup(context):
    return [Node(package='simulator',executable='referee_system',parameters=[
        str(Path(share('simulator'))/'config/referee_system.yaml'),
        {'use_sim_time':True,'robot_color':LaunchConfiguration('robot_color').perform(context)=='red'}])]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot_color',default_value='blue'),OpaqueFunction(function=setup)])
