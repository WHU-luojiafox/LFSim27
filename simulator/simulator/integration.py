"""Derive simulation navigation settings from the imported physical model."""
import math
from pathlib import Path
import numpy as np
import yaml

from description.model import load_config
from description.imported import resolve_resource
from description.inspection import joint_transforms, collision_envelope


def hole_settings(integration):
    """One scene-level entrypoint, with a checked legacy passage_height alias."""
    navigation = integration['navigation']
    hole = dict(navigation.get('hole', {}))
    legacy = navigation.get('passage_height')
    if 'passage_height' in navigation and 'hole' in navigation:
        if legacy != hole.get('height'):
            raise ValueError('Conflicting navigation.passage_height and navigation.hole.height')
    hole.setdefault('height', legacy)
    hole.setdefault('enabled', hole['height'] is not None)
    if not isinstance(hole['enabled'], bool):
        raise ValueError('navigation.hole.enabled must be a boolean')
    defaults = {'max_speed': .20, 'lateral_speed': .05, 'retreat_speed': .15,
                'heading_tolerance': .025,
                'prepare_distance': 1., 'entry_margin': .10, 'exit_margin': .15}
    for key, default in defaults.items():
        value = hole.setdefault(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.:
            raise ValueError('navigation.hole.'+key+' must be finite and positive')
    height = hole['height']
    if height is not None and (isinstance(height, bool) or not isinstance(height, (int, float))
                               or not math.isfinite(height) or height <= 0.):
        raise ValueError('navigation.hole.height must be finite and positive')
    if hole['enabled'] and height is None:
        raise ValueError('An enabled passage requires navigation.hole.height')
    tunnels = hole.setdefault('tunnels', {})
    if not isinstance(tunnels, dict):
        raise ValueError('navigation.hole.tunnels must be a mapping keyed by passage name')
    ramp = hole.get('ramp_passage')
    if ramp is not None:
        if not isinstance(ramp, dict) or set(ramp) != {'entry', 'exit', 'lateral_tolerance'}:
            raise ValueError('navigation.hole.ramp_passage requires stations and lateral_tolerance')
        if not all(type(value) in (int, float) and math.isfinite(value) for value in ramp.values()):
            raise ValueError('Ramp passage offsets must be finite')
        if not ramp['entry'] < 0 < ramp['exit']:
            raise ValueError('Ramp passage stations must straddle its tunnel center')
        if ramp['lateral_tolerance'] <= 0.:
            raise ValueError('Ramp passage lateral_tolerance must be positive')
    from description.model import identifier
    for name, tunnel in tunnels.items():
        identifier(name)
        if not isinstance(tunnel, dict):
            raise ValueError('Passage '+name+' must contain x/y/yaw/length/width/height')
        for key in ('x', 'y', 'yaw', 'length', 'width', 'height'):
            value = tunnel.get(key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError('Invalid passage '+name+'.'+key)
            if key in ('length', 'width', 'height') and value <= 0.:
                raise ValueError('Passage '+name+'.'+key+' must be positive')
        if 'ramp_control_offset' in tunnel:
            offset = tunnel['ramp_control_offset']
            if ramp is None or type(offset) not in (int, float) or not math.isfinite(offset):
                raise ValueError('Passage '+name+' requires a finite offset and a ramp_passage template')
    return hole


def model_geometry(model):
    import xml.etree.ElementTree as ET
    source = ET.parse(model['_urdf_file']).getroot()
    poses = {}
    for label, key in (('restored', 'fold_up'), ('folded', 'fold_down')):
        target = model['calibration'].get(key)
        if target is None: raise ValueError('Confirmed fold/restore poses are required')
        values = {model['roles'][role]['joint']: angle for role, angle in target.items()}
        poses[label] = collision_envelope(model, joint_transforms(source, values))
    lo = np.min([p['bounds_m'][0] for p in poses.values()], axis=0)
    hi = np.max([p['bounds_m'][1] for p in poses.values()], axis=0)
    length, width = 2*np.maximum(np.abs(lo[:2]), np.abs(hi[:2]))
    return {'length': float(length), 'width': float(width),
            'radius': float(np.hypot(length/2, width/2)),
            'height': poses['restored']['height_m'],
            'folded_height': poses['folded']['height_m'],
            'z_min': float(lo[2]), 'z_max': float(hi[2]),
            'folded_z_max': float(poses['folded']['bounds_m'][1][2])}


def navigation_overrides(model, integration):
    geometry = model_geometry(model); clearance = float(integration['navigation']['clearance'])
    if not math.isfinite(clearance) or clearance < 0.:
        raise ValueError('navigation.clearance must be finite and nonnegative')
    hole = hole_settings(integration)
    # Component bounds ensure the diagonal velocity norm fits the physical cap.
    speed = float(model['simulation']['max_linear_speed'])/math.sqrt(2.)
    omega = float(model['simulation']['max_yaw_rate'])
    acceleration = float(integration['navigation']['acceleration'])
    angular_acceleration = float(integration['navigation']['angular_acceleration'])
    slope_prepare = float(integration['navigation'].get('slope_prepare_distance', .05))
    if not math.isfinite(slope_prepare) or slope_prepare <= 0.:
        raise ValueError('slope_prepare_distance must be finite and positive')
    goal_tolerance = float(integration['navigation'].get('goal_tolerance', .15))
    goal_deadzone = float(integration['navigation'].get('goal_deadzone', .08))
    if not (math.isfinite(goal_tolerance) and math.isfinite(goal_deadzone)
            and 0. <= goal_deadzone < goal_tolerance):
        raise ValueError('Navigation goal_deadzone must be nonnegative and smaller than goal_tolerance')
    params = {'use_sim_time': True, 'node.debug.enable': True,
        'omni.body_frame': model['base_frame'], 'omni.big_yaw_frame': model['frame_aliases']['big_yaw'],
        'omni.robot.footprint': 'rectangle', 'omni.robot.length': geometry['length'],
        'omni.robot.width': geometry['width'], 'omni.robot.radius': geometry['radius'],
        'omni.robot.height': geometry['height'], 'omni.robot.clearance': clearance,
        'omni.hole.deformed_length': geometry['length'], 'omni.hole.deformed_width': geometry['width'],
        'omni.hole.deformed_radius': geometry['radius'], 'omni.hole.deformed_height': geometry['folded_height'],
        'omni.hole.blockage.retreat_speed': min(hole['retreat_speed'], speed),
        'omni.hole.transform_timeout': float(model['simulation']['transform_timeout'])+1.,
        'omni.spin.slow': omega, 'omni.spin.fast': omega,
        'path_planner.search_dynamics.velocity_max': speed,
        'path_planner.search_dynamics.angular_velocity_max': omega,
        'path_planner.search_dynamics.tangential_acceleration_max': acceleration,
        'path_planner.search_dynamics.angular_acceleration_max': angular_acceleration,
        'path_planner.search_dynamics.lateral_acceleration_max': acceleration,
        'path_planner.endpoint_handling.goal_reached_distance': goal_tolerance,
        'mpc.hold.goal_weights.goal_deadzone': goal_deadzone,
        # Slope alignment stops before rotating the gimbal. Keep the planner's
        # complete footprint + grid padding; reserve the configured clearance
        # around each slope rather than the generic large-platform margins.
        'omni.slope.prepare_distance': slope_prepare,
        'omni.slope.entry_margin': max(clearance, .01),
        'omni.slope.exit_margin': max(clearance, .01),
        'node.chassis_status_timeout_seconds': float(integration['health']['feedback_timeout'])}
    from ament_index_python.packages import get_package_share_directory
    nav = yaml.safe_load((Path(get_package_share_directory('nav_executor_omni'))/'config/navigation.yaml').read_text())['/**']['ros__parameters']
    for profile in nav['capability_management']['profiles']:
        prefix = 'capability_management.profiles.'+profile
        for component, limit in (('velocity', speed), ('lateral_velocity', speed), ('angular_velocity', omega)):
            for bound, sign in (('min', -1.), ('max', 1.)):
                params[prefix+'.command_envelope.'+component+'.'+bound] = sign*limit
        for field, value in (('velocity_rate_max', acceleration), ('lateral_velocity_rate_max', acceleration),
                              ('angular_velocity_rate_max', angular_acceleration), ('lateral_acceleration_max', acceleration)):
            params[prefix+'.command_dynamics.'+field] = value
    for terrain in ('hole', 'slope'):
        for field, value in (('max_speed', speed), ('max_omega', omega), ('align_max_omega', omega),
                              ('align_timeout', 20.), ('lateral_speed', speed)):
            params['omni.'+terrain+'.'+field] = value
    for i, wheel in enumerate(model['wheels']):
        for field in ('x', 'y', 'rolling_angle', 'radius', 'max_angular_speed'):
            params[f'omni.wheels.w{i}.{field}'] = float(wheel[field])
    params.update({'omni.hole.max_speed': min(hole['max_speed'], speed),
                   'omni.hole.lateral_speed': min(hole['lateral_speed'], speed),
                   **{'omni.hole.'+key: float(hole[key]) for key in
                      ('prepare_distance', 'entry_margin', 'exit_margin', 'heading_tolerance')}})
    height = hole['height']
    if not hole['enabled']:
        # This numeric value only satisfies the executor's shape consistency
        # checks. Traversal is disabled; it is not a claimed field clearance.
        params['omni.hole.height'] = geometry['folded_height']+clearance+1.e-6
        for direction in ('up', 'down'):
            params['terrain_traversal.directional_labels.hole.'+direction] = ['disabled']
    else:
        height = float(height)
        if height <= geometry['folded_height']+clearance:
            raise ValueError('Configured passage height does not clear the folded physical robot')
        params['omni.hole.height'] = height
        for direction in ('up', 'down'):
            params['terrain_traversal.directional_labels.hole.'+direction] = ['deform_passage']
        if hole['tunnels']:
            params['omni.tunnel_names'] = list(hole['tunnels'])
        for name, tunnel in hole['tunnels'].items():
            if tunnel['height'] <= geometry['folded_height']+clearance:
                raise ValueError('Passage '+name+' does not clear the folded physical robot')
            if tunnel['width'] <= geometry['width']+2*clearance:
                raise ValueError('Passage '+name+' does not clear the folded robot width')
            params.update({'omni.tunnels.'+name+'.'+key: float(value) for key, value in tunnel.items()
                           if key in ('x', 'y', 'yaw', 'length', 'width', 'height')})
            if 'ramp_control_offset' in tunnel:
                prefix = 'omni.tunnels.'+name+'.ramp.'
                params[prefix+'enabled'] = True
                params[prefix+'control_offset'] = float(tunnel['ramp_control_offset'])
                params.update({prefix+key: float(value) for key, value in hole['ramp_passage'].items()})
    if not integration['navigation']['enable_slopes']:
        for direction in ('up', 'down'):
            params['terrain_traversal.directional_labels.slope.'+direction] = ['disabled']
    if hole['enabled'] and any('ramp_control_offset' in tunnel for tunnel in hole['tunnels'].values()):
        calibration = model['calibration']
        joint_travel = max(abs(angle-calibration['fold_up'][role])
                           for role, angle in calibration['fold_down'].items())
        params['path_planner.ramp_passage.transform_time_estimate'] = (
            joint_travel/float(model['simulation']['transform_joint_speed'])
            + float(model['simulation']['transform_settle_time']))
    return params, geometry


def initial_alignment(model, spawn):
    """Known spawn prior, expressed at the LIO initial sensor origin/heading."""
    import xml.etree.ElementTree as ET
    source = ET.parse(model['_urdf_file']).getroot()
    values = {model['roles'][role]['joint']: q for role, q in model['calibration']['fold_up'].items()}
    sensor = joint_transforms(source, values)[model['sensors']['lidar_imu']['link']]
    yaw = spawn[3]; c, s = math.cos(yaw), math.sin(yaw)
    body = np.eye(4); body[:3, :3] = [[c,-s,0.],[s,c,0.],[0.,0.,1.]]; body[:3, 3] = spawn[:3]
    world_sensor = body@sensor
    heading = math.atan2(world_sensor[1,0], world_sensor[0,0])
    return [*map(float, world_sensor[:3,3]), 0., 0., math.sin(heading/2), math.cos(heading/2)]


def resource(value):
    return '' if not value else str(resolve_resource(value))
