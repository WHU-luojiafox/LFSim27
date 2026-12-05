"""RMUC 2027 imported terrain and sentry; scene configuration owns the spawn pose."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package = Path(get_package_share_directory('simulator'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_world_path', default_value=str(package / 'config/rmuc_2027.yaml'),
            description='Scene selection and robot spawn configuration'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / 'launch/bringup_sim.launch.py')),
            launch_arguments={'gz_world_path': LaunchConfiguration('gz_world_path')}.items()),
    ])
