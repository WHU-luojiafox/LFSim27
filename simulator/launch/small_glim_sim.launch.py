"""LIO sensor integration; retain simulator TF and isolate the SLAM odom frame."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from description.imported import resolve_resource
from description.model import load_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from simulator.integration import model_geometry


def setup(context):
    config = load_config(resolve_resource(LaunchConfiguration('model_config').perform(context)))
    lidar = config.get('sensors', {}).get('lidar', {})
    imu = config.get('sensors', {}).get('lidar_imu', {})
    if not lidar.get('enabled') or not imu.get('enabled') or lidar['link'] != imu['link']:
        raise ValueError('This simulation LIO profile requires co-located lidar and IMU on the same physical link')
    mapping = LaunchConfiguration('mapping').perform(context).lower()
    if mapping not in ('true', 'false'):
        raise ValueError('mapping must be true or false')
    configs = sorted((Path(get_package_share_directory('small_glim')) / 'config').glob('params_*.yaml'))
    parameters = {
        'use_sim_time': True,
        'node.imu_sub_topic': '/sim/imu',
        'node.lidar_sub_topic': '/sim/slam_points',
        'node.imu_frame_id': imu['frame'],
        'node.lidar_frame_id': lidar['frame'],
        'node.acc_scale': 1.0,
        'node.enable_tf_publish': False,
        'node.odometry_frame_id': 'slam_odom',
        'node.enable_mapping': mapping == 'true',
        'node.use_mapping_trigger': False,
        'node.imu_time_offset': 0.0,
        'node.lidar_time_offset': 0.0,
        'sensors.T_lidar_imu': [0., 0., 0., 0., 0., 0., 1.],
        'sensors.global_shutter_lidar': True,
        'sensors.ring_field': 'ring',
        # Preserve raw impact acceleration; lower its confidence instead of clipping.
        'sensors.imu_saturation_mult': float(LaunchConfiguration('imu_saturation_mult').perform(context)),
        'mapping.output_root': LaunchConfiguration('output_root').perform(context),
        'mapping.publish_period': float(LaunchConfiguration('publish_period').perform(context)),
        'mapping.autosave_period': float(LaunchConfiguration('autosave_period').perform(context)),
        'mapping.downsample_every_n_keyframes': int(LaunchConfiguration('downsample_every_n_keyframes').perform(context)),
    }
    geometry = model_geometry(config)
    filter_self = LaunchConfiguration('self_filter').perform(context).lower()=='true'
    actions = [
        Node(package='simulator', executable='lidar_for_slam',
             parameters=[{'use_sim_time': True,'self_filter':filter_self,'body_frame':config['base_frame'],
                 'self_model_config': LaunchConfiguration('model_config').perform(context),
                 'self_radius':geometry['radius']+.03,'self_z_min':geometry['z_min']-.03,
                 'self_z_max':geometry['z_max']+.03}], output='screen'),
        Node(package='small_glim', executable='small_glim_node',
             parameters=[*map(str, configs), parameters], output='screen',
             sigterm_timeout='50', sigkill_timeout='10'),
        LogInfo(msg='Simulation LIO uses /sim/imu and /sim/slam_points; outputs are in slam_odom, simulator TF remains authoritative.'),
    ]
    if LaunchConfiguration('body_tf').perform(context).lower() == 'true':
        actions.append(Node(package='simulator', executable='localization_body',
                            parameters=[{'use_sim_time': True, 'body_frame': config['base_frame'],
                                         'max_linear_speed':float(LaunchConfiguration('max_body_linear_speed').perform(context)),
                                         'max_angular_speed':float(LaunchConfiguration('max_body_angular_speed').perform(context)),
                                         'sensor_frame': imu['frame']}], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model_config', default_value='package://description/config/desktop_robot.yaml'),
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('body_tf', default_value='false'),
        DeclareLaunchArgument('self_filter', default_value='false'),
        DeclareLaunchArgument('imu_saturation_mult', default_value='3.0'),
        DeclareLaunchArgument('max_body_linear_speed', default_value='3.0'),
        DeclareLaunchArgument('max_body_angular_speed', default_value='2.0'),
        DeclareLaunchArgument('output_root', default_value='~/mapping'),
        DeclareLaunchArgument('publish_period', default_value='1.0'),
        DeclareLaunchArgument('autosave_period', default_value='30.0'),
        DeclareLaunchArgument('downsample_every_n_keyframes', default_value='20'),
        OpaqueFunction(function=setup),
    ])
