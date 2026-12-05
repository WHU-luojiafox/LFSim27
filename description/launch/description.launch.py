"""Preview the same placeholder geometry used by simulator."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from description.model import load_config, render

def generate_launch_description():
    config = load_config(Path(get_package_share_directory('description'))/'config/lfsentry_omni.yaml')
    return LaunchDescription([Node(package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': render(config, urdf=True)}])])
