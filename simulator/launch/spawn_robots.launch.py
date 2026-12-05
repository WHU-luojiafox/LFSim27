"""Generate and spawn the sentry, then assemble its C++ robot-base modules.
Adapted from Sim_ref/rmoss2/rmu_gazebo_simulator/launch/spawn_robots.launch.py.
"""
from pathlib import Path
import json
import math
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent, LogInfo
from launch.event_handlers import OnShutdown, OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from description.model import identifier, load_config, render
from description.imported import resolve_resource
from simulator.simulation import simulation_model, bridge_config


def setup(context):
    def arg(name): return LaunchConfiguration(name).perform(context)
    def flag(name):
        value = arg(name).lower()
        if value not in ("true", "false"): raise ValueError(name + " must be true or false")
        return value == "true"
    config = load_config(resolve_resource(arg("model_config")))
    imported = config.get('type') in ('urdf_three_axis', 'urdf_four_axis')
    lidar_enabled = not imported or config.get('sensors', {}).get('lidar', {}).get('enabled', False)
    lidar_imu_enabled = imported and config.get('sensors', {}).get('lidar_imu', {}).get('enabled', False)
    name = identifier(arg("robot_name") or config["name"])
    namespace = arg("namespace").strip("/")
    if namespace or arg("frame_prefix"):
        raise ValueError("Native navigation currently requires empty namespace and frame_prefix")
    prefix = arg("frame_prefix")
    if prefix and not prefix.endswith("/"): prefix += "/"
    world = Path(arg("world")).expanduser().resolve(strict=True)
    world_node = ET.parse(world).getroot().find("world")
    if world_node is None: raise ValueError("world must be a world SDF file")
    world_name = world_node.get("name")
    with open(arg("drive_config"), encoding="utf-8") as stream:
        drive = yaml.safe_load(stream)
    external = Path(arg("model_sdf")).read_text() if arg("model_sdf") else None
    if external and not arg("robot_urdf"):
        raise ValueError("Supply robot_urdf together with model_sdf for matching TF")
    if imported and (external or arg('robot_urdf')):
        raise ValueError('Select imported geometry through its single model_config profile')
    sdf = simulation_model(config, drive, name, prefix, external)
    urdf = Path(arg("robot_urdf")).read_text() if arg("robot_urdf") else render(config, urdf=True)
    ET.fromstring(urdf)
    pose = []
    for key in ("x", "y", "z", "yaw"):
        value = float(arg(key))
        if not math.isfinite(value): raise ValueError("Invalid spawn pose: " + key)
        pose.append(str(value))
    directory = tempfile.TemporaryDirectory(prefix="lfsim_")
    sdf_path = Path(directory.name) / "robot.sdf"
    sdf_path.write_text(sdf)
    bridges = Path(directory.name) / "bridge.yaml"
    bridges.write_text(yaml.safe_dump(bridge_config(name, namespace, False,
                                                  sensors=lidar_enabled, imu=lidar_imu_enabled)))
    parameters = {"use_sim_time": True, "robot_name": name, "world_name": world_name,
                  "robot_color": arg("robot_color") == "red",
                  "chassis_controller.frame": config.get('base_frame', config['base_link']),
                  "chassis_controller.command_timeout": float(drive['command_timeout']),
                  "odometry_publisher.child_frame_id": config.get('base_frame', config['base_link']),
                  "odometry_publisher.publish_tf": flag('publish_tf')}
    if imported:
        four_axes = config['type'] == 'urdf_four_axis'
        hold_roles = ['big_yaw','fold','yaw','pitch'] if four_axes else ['yaw','fold','pitch']
        parameters.update({'model_profile': config['type'], 'enable_shooter': False,
                           'chassis_controller.command_topic': config['simulation']['manual_velocity_topic'],
                           'odometry_publisher.publish_imu_world': False,
                           'joint_mapping.require_all_roles': True,
                           'imported_pose.feedback_timeout': float(config['simulation']['feedback_timeout']),
                           'imported_pose.feedback_future_tolerance': float(config['simulation'].get('feedback_future_tolerance', 0.)),
                           'imported_pose.hold_tolerance': float(config['simulation']['hold_tolerance']),
                           'imported_pose.calibration_json': json.dumps(config['calibration'], allow_nan=False),
                           'imported_pose.roles': hold_roles,
                           'imported_pose.command_signs': [float(config['roles'][role]['feedback_sign']) for role in hold_roles],
                           'imported_pose.yaw_shared': not four_axes})
        parameters['imported_pose.lidar_enabled'] = lidar_enabled
        parameters['imported_pose.lidar_imu_enabled'] = lidar_imu_enabled
        if flag('integrated_control'):
            if not four_axes: raise ValueError('Integrated control requires the four-axis profile')
            from description.inspection import joint_transforms
            import numpy as np
            source_robot = ET.parse(config['_urdf_file']).getroot()
            joint = source_robot.find("joint[@name='"+config['roles']['big_yaw']['joint']+"']")
            axis = joint_transforms(source_robot)[joint.find('child').get('link')][:3,:3] @ np.array(
                [float(x) for x in joint.find('axis').get('xyz').split()])
            if np.linalg.norm(axis[:2]) > 1e-4 or abs(abs(axis[2])-1.) > 1e-4:
                raise ValueError('Integrated heading control requires Big Yaw about chassis Z')
            parameters.update({'enable_command_mux': True,
                'chassis_controller.command_topic': '/sim/selected_cmd_vel',
                'command_mux.frame': config.get('base_frame', config['base_link']),
                'command_mux.max_linear_speed': float(config['simulation']['max_linear_speed']),
                'command_mux.max_yaw_rate': float(config['simulation']['max_yaw_rate']),
                'imported_pose.mode_topic': '/sim/selected_chassis_cmd',
                'imported_pose.navigation_enabled': True,
                'imported_pose.big_yaw_axis_sign': float(axis[2])})
        poses = [config['calibration'].get(key) for key in ('fold_down', 'fold_up')]
        parameters['imported_pose.folding_enabled'] = all(pose is not None for pose in poses)
        if parameters['imported_pose.folding_enabled']:
            # Config uses original URDF radians; the controller compares mapped encoder angles.
            for target_name, target_pose in zip(('fold_targets', 'restore_targets'), poses):
                parameters['imported_pose.'+target_name] = [
                    float(target_pose[role]*config['roles'][role]['feedback_sign']) for role in hold_roles]
            joints = {joint.get('name'): joint for joint in ET.parse(config['_urdf_file']).getroot().findall('joint')}
            speed = float(config['simulation']['transform_joint_speed'])
            parameters['imported_pose.joint_speeds'] = [
                min(speed, float(joints[config['roles'][role]['joint']].find('limit').get('velocity')))
                if joints[config['roles'][role]['joint']].find('limit') is not None else speed
                for role in hold_roles]
            for key in ('transform_timeout', 'transform_settle_time', 'transform_joint_velocity_tolerance',
                        'transform_stop_linear_speed', 'transform_stop_yaw_rate'):
                parameters['imported_pose.'+key] = float(config['simulation'][key])
        for field, role in [('big_yaw','big_yaw' if four_axes else 'yaw'), ('yaw','yaw'), ('roll','fold'), ('pitch','pitch')]:
            spec = config['roles'][role]
            parameters['joint_mapping.'+field] = [spec['joint']]
            parameters['joint_mapping.'+field+'_sign'] = float(spec['feedback_sign'])
    else:
        parameters.update({'terrain_controller.roll_down': float(config['articulation']['roll_lower']),
                           'terrain_controller.roll_up': float(config['articulation']['roll_upper'])})
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _: directory.cleanup() or [])]))]
    spawn = Node(package="ros_gz_sim", executable="create", namespace=namespace,
        arguments=["-world", world_name, "-file", str(sdf_path), "-name", name,
                   "-allow_renaming", "false", "-x", pose[0], "-y", pose[1], "-z", pose[2], "-Y", pose[3]],
        output="screen")
    def spawned(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Robot spawn failed"))]
        return []
    actions += [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawned)), spawn,
        Node(package="ros_gz_bridge", executable="parameter_bridge", namespace=namespace,
             parameters=[{"config_file": str(bridges), "use_sim_time": True}], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=namespace,
             parameters=[{"robot_description": urdf, "use_sim_time": True, "frame_prefix": prefix}], output="screen"),
        Node(package="gz_base", executable="sentry_robot_base", namespace=namespace,
             parameters=[arg("base_params"), parameters],
             output="screen"),
        LogInfo(msg=f"LFSim27 robot={name}, world={world_name}, namespace=/{namespace}")]
    return actions


def generate_launch_description():
    description = Path(get_package_share_directory("description"))
    bringup = Path(get_package_share_directory("simulator"))
    defaults = {
        "base_params": (str(bringup / "config/base_params.yaml"), "C++ controller parameters"),
        "robot_color": ("blue", "blue or red"),
        "model_config": (str(description / "config/lfsentry_omni.yaml"), "Robot dimensions, mass and wheel layout"),
        "drive_config": (str(bringup / "config/omni_drive.yaml"), "Independent drive controller configuration"),
        "world": (str(bringup / "resource/worlds/empty_world.sdf"), "World SDF path; internal world name is read automatically"),
        "robot_name": ("", "Gazebo model name; defaults to model_config name"),
        "namespace": ("", "ROS namespace"),
        "frame_prefix": ("", "TF frame prefix; use distinct prefixes for multiple robots"),
        "model_sdf": ("", "Optional custom geometry SDF without a drive controller"),
        "robot_urdf": ("", "Matching URDF; required when model_sdf is provided"),
        "headless": ("false", "Run server only"),
        "start_gazebo": ("true", "False when spawning into an existing server"),
        "bridge_clock": ("true", "Only one clock bridge per simulation"),
        "publish_tf": ("true", "Publish ground-truth odom to base TF"),
        "integrated_control": ("false", "Use native manual/auto command arbitration"),
        "x": ("0", "Initial world x"), "y": ("0", "Initial world y"),
        "z": ("0.02", "Initial model z offset"), "yaw": ("0", "Initial yaw in radians"),
    }
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v[0], description=v[1])
                              for k, v in defaults.items()] + [OpaqueFunction(function=setup)])
