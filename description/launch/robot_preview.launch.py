"""Preview the imported robot, or view an existing simulation without extra publishers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from description.imported import resolve_resource
from description.model import load_config, render


def setup(context):
    share = Path(get_package_share_directory('description'))
    config = load_config(resolve_resource(LaunchConfiguration('model_config').perform(context)))
    live = LaunchConfiguration('live').perform(context).lower()
    if live not in ('true', 'false'):
        raise ValueError('live must be true or false')
    live = live == 'true'
    actions = []
    if not live:
        urdf = render(config, urdf=True)
        actions += [Node(package='robot_state_publisher', executable='robot_state_publisher',
                         parameters=[{'robot_description': urdf}], output='screen'),
                    Node(package='joint_state_publisher', executable='joint_state_publisher',
                         parameters=[{'robot_description': urdf}], output='screen')]
    actions.append(Node(package='rviz2', executable='rviz2',
                        arguments=['-d', str(share / 'rviz' / ('robot_live.rviz' if live else 'robot.rviz')),
                                   '-f', 'map' if live else config['base_link']],
                        parameters=[{'use_sim_time': live}],
                        condition=IfCondition(LaunchConfiguration('rviz')), output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Show the imported model in RViz'),
        DeclareLaunchArgument('live', default_value='false',
                              description='Use existing simulation TF/joint feedback; start no state publishers'),
        DeclareLaunchArgument('model_config', default_value='package://description/config/desktop_robot.yaml'),
        OpaqueFunction(function=setup),
    ])
