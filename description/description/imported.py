"""Imported geometry and explicitly unknown calibration, independent of controllers."""
import copy
import hashlib
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


def resolve_resource(value):
    if value.startswith('package://'):
        package, relative = value[len('package://'):].split('/', 1)
        return Path(get_package_share_directory(package)) / relative
    return Path(value).expanduser().resolve()


def wheel_friction_direction(joint, collision):
    """Wheel axle in collision coordinates; invariant under wheel spin."""
    axis_node = joint.find('axis')
    axis = [float(x) for x in (axis_node.get('xyz', '1 0 0')
                              if axis_node is not None else '1 0 0').split()]
    if len(axis) != 3 or not all(math.isfinite(x) for x in axis):
        raise ValueError('Invalid wheel axis: '+joint.get('name'))
    norm = math.sqrt(sum(x*x for x in axis))
    if norm < 1e-12:
        raise ValueError('Zero wheel axis: '+joint.get('name'))
    axis = [x/norm for x in axis]
    roll, pitch, yaw = collision['pose'][3:]
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                             math.sin(pitch), math.cos(yaw), math.sin(yaw))
    rotation = ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                (-sp, cp*sr, cp*cr))
    direction = [sum(rotation[j][i]*axis[j] for j in range(3)) for i in range(3)]
    if collision['shape'] != 'cylinder' or abs(direction[2]) < 1-1e-6:
        raise ValueError('Directional friction requires a cylinder aligned with its wheel axis: '
                         +joint.get('name'))
    return direction


def validate_profile(config):
    from description.model import identifier, positive
    config = copy.deepcopy(config)
    for key in ('name', 'base_link', 'base_frame'):
        identifier(config[key])
    source = resolve_resource(config['urdf'])
    if hashlib.sha256(source.read_bytes()).hexdigest() != config['urdf_sha256']:
        raise ValueError('Imported URDF changed; update and revalidate its profile geometry')
    robot = ET.parse(source).getroot()
    mesh_uris = {mesh.get('filename') for mesh in robot.findall('.//mesh')}
    if set(config['mesh_sha256']) != mesh_uris:
        raise ValueError('Mesh hash metadata must match all imported meshes')
    for uri, expected in config['mesh_sha256'].items():
        if hashlib.sha256(resolve_resource(uri).read_bytes()).hexdigest() != expected:
            raise ValueError('Imported mesh changed; revalidate collision geometry: '+uri)
    links = {node.get('name') for node in robot.findall('link')}
    joints = {node.get('name'): node for node in robot.findall('joint')}
    if config['base_link'] not in links:
        raise ValueError('Imported base_link is absent')
    if config['base_frame'] != config['base_link'] and config['base_frame'] in links:
        raise ValueError('The chassis frame alias conflicts with an existing link')
    roles = {'yaw', 'fold', 'pitch'}
    if config['type'] == 'urdf_four_axis': roles.add('big_yaw')
    if set(config['roles']) != roles:
        raise ValueError('Role definitions do not match the imported profile type')
    role_joints = []
    for name, role in config['roles'].items():
        allowed = ('revolute', 'continuous') if name in ('yaw', 'big_yaw') else ('revolute',)
        if role['joint'] not in joints or joints[role['joint']].get('type') not in allowed:
            raise ValueError('Missing or incompatible role joint: '+role['joint'])
        if role['feedback_sign'] not in (-1., 1.):
            raise ValueError('feedback_sign must be +1 or -1')
        role_joints.append(role['joint'])
    if len(set(role_joints)) != len(roles):
        raise ValueError('Imported roles must refer to distinct physical joints')
    poses = [config['calibration'].get(key) for key in ('fold_down', 'fold_up')]
    if any(pose is not None for pose in poses):
        if any(not isinstance(pose, dict) or set(pose) != roles for pose in poses):
            raise ValueError('Fold and restore poses must both cover every mechanism role')
        for pose in poses:
            for role, value in pose.items():
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError('Invalid raw URDF pose angle: '+role)
                joint = joints[config['roles'][role]['joint']]
                if joint.get('type') == 'revolute':
                    limit = joint.find('limit')
                    if limit is None or not float(limit.get('lower')) <= value <= float(limit.get('upper')):
                        raise ValueError('Pose angle exceeds URDF limits: '+role)
        for key in ('transform_joint_speed', 'transform_timeout', 'transform_settle_time',
                    'transform_joint_velocity_tolerance', 'transform_stop_linear_speed',
                    'transform_stop_yaw_rate'):
            positive(config['simulation'][key], 'simulation.'+key)
    aliases = config.get('frame_aliases', {})
    if not isinstance(aliases, dict):
        raise ValueError('frame_aliases must be a mapping of roles to frame names')
    if aliases and set(aliases) != roles:
        raise ValueError('Frame aliases must cover exactly the imported mechanism roles')
    reserved = links | {config['base_frame']}
    for role, frame in aliases.items():
        identifier(frame)
        if frame in reserved:
            raise ValueError('Duplicate or conflicting imported frame alias: '+frame)
        if 'simulation_'+role+'_frame' in joints:
            raise ValueError('Imported frame alias joint conflicts with the source URDF')
        reserved.add(frame)
    link_aliases = config.get('link_frame_aliases', {})
    if not isinstance(link_aliases, dict):
        raise ValueError('link_frame_aliases must map frame names to physical links')
    for frame, parent in link_aliases.items():
        identifier(frame)
        if parent not in links or frame in reserved or 'simulation_frame_'+frame in joints:
            raise ValueError('Invalid or conflicting physical-link frame alias: '+frame)
        reserved.add(frame)
    sensors = config.get('sensors', {})
    if not isinstance(sensors, dict) or set(sensors) - {'lidar', 'lidar_imu'}:
        raise ValueError('Imported sensors support lidar and lidar_imu')
    if 'lidar_imu' in sensors:
        imu = sensors['lidar_imu']
        if not isinstance(imu, dict) or not isinstance(imu.get('enabled'), bool):
            raise ValueError('sensors.lidar_imu.enabled must be a boolean')
        if imu['enabled']:
            if imu.get('link') not in links:
                raise ValueError('Lidar IMU must be attached to a physical link')
            frame = imu.get('frame')
            if frame != imu['link'] and link_aliases.get(frame) != imu['link']:
                raise ValueError('Lidar IMU frame must coincide with its physical sensor origin')
            identifier(frame)
            positive(imu['rate'], 'sensors.lidar_imu.rate')
    if 'lidar' in sensors:
        lidar = sensors['lidar']
        if not isinstance(lidar, dict) or not isinstance(lidar.get('enabled'), bool):
            raise ValueError('sensors.lidar.enabled must be a boolean')
        if not isinstance(lidar.get('ignore_housing', False), bool):
            raise ValueError('sensors.lidar.ignore_housing must be a boolean')
        if lidar['enabled']:
            if lidar.get('link') not in links:
                raise ValueError('Lidar must be attached to a physical link')
            frame = lidar.get('frame')
            if frame != lidar['link'] and link_aliases.get(frame) != lidar['link']:
                raise ValueError('Lidar frame must coincide with its physical scan origin')
            identifier(frame)
            for key in ('rate', 'min_range', 'max_range', 'range_resolution'):
                positive(lidar[key], 'sensors.lidar.'+key)
            if lidar['min_range'] >= lidar['max_range']:
                raise ValueError('Lidar minimum range must be below its maximum')
            for key in ('samples', 'vertical_samples'):
                if isinstance(lidar[key], bool) or not isinstance(lidar[key], int) or lidar[key] < 2:
                    raise ValueError('Lidar sample counts must be integers >= 2')
            for axis, bound in (('horizontal', math.pi), ('vertical', math.pi/2)):
                lo, hi = (lidar[axis+'_'+key+'_angle'] for key in ('min', 'max'))
                if not all(isinstance(x, (int, float)) and not isinstance(x, bool)
                           and math.isfinite(x) for x in (lo, hi)) or not -bound <= lo < hi <= bound:
                    raise ValueError('Invalid lidar '+axis+' field of view')
    if len(config['wheels']) != 4:
        raise ValueError('This profile requires four continuous wheel joints')
    if len({wheel['joint'] for wheel in config['wheels']}) != 4:
        raise ValueError('Wheel joints must be distinct')
    controlled = set(role_joints) | {wheel['joint'] for wheel in config['wheels']}
    movable = {name for name, joint in joints.items() if joint.get('type') != 'fixed'}
    if len(controlled) != len(role_joints)+4 or controlled != movable:
        raise ValueError('Every movable joint must have exactly one physical wheel or mechanism role')
    for wheel in config['wheels']:
        identifier(wheel['name'])
        if wheel['joint'] not in joints or joints[wheel['joint']].get('type') != 'continuous':
            raise ValueError('Missing continuous wheel: '+wheel['joint'])
        for key in ('x', 'y', 'rolling_angle'):
            if not math.isfinite(float(wheel[key])):
                raise ValueError('Non-finite wheel geometry')
        positive(wheel['radius'], 'wheel radius')
        wheel['max_angular_speed'] = positive(config['simulation']['max_wheel_speed'], 'simulation wheel cap')
    for key, value in config['simulation'].items():
        if key == 'manual_velocity_topic':
            if value != '/sim/manual_cmd_vel':
                raise ValueError('Uncalibrated motion must use /sim/manual_cmd_vel')
        else:
            positive(value, 'simulation.'+key)
    if set(config['collisions']) != links:
        raise ValueError('Collision metadata must cover exactly the imported links')
    if len(config['color']) != 4 or any(not math.isfinite(x) or not 0<=x<=1 for x in config['color']):
        raise ValueError('Color must contain four finite values in [0,1]')
    for collision in config['collisions'].values():
        if len(collision['pose']) != 6 or not all(math.isfinite(x) for x in collision['pose']):
            raise ValueError('Invalid collision pose')
        if collision['shape'] == 'box':
            if len(collision['size']) != 3:
                raise ValueError('A box requires three dimensions')
            for value in collision['size']: positive(value, 'collision size')
        elif collision['shape'] == 'cylinder':
            positive(collision['radius'], 'collision radius')
            positive(collision['length'], 'collision length')
        elif collision['shape'] == 'mesh':
            if not isinstance(collision.get('uri'), str) or not collision['uri'].startswith('package://'):
                raise ValueError('Collision meshes must have a package URI')
        else:
            raise ValueError('Unsupported imported collision shape')
    collision_meshes = {c['uri'] for c in config['collisions'].values() if c['shape'] == 'mesh'}
    if set(config.get('collision_mesh_sha256', {})) != collision_meshes:
        raise ValueError('Collision mesh hashes must cover exactly the generated collision meshes')
    for uri, expected in config.get('collision_mesh_sha256', {}).items():
        if hashlib.sha256(resolve_resource(uri).read_bytes()).hexdigest() != expected:
            raise ValueError('Collision mesh changed; regenerate and verify its envelope: '+uri)
    if 'wheel_friction' in config:
        friction = config['wheel_friction']
        if not isinstance(friction, dict) or set(friction) != {'rolling', 'lateral'}:
            raise ValueError('wheel_friction requires rolling and lateral coefficients')
        for key, value in friction.items():
            value = float(value)
            if not math.isfinite(value) or value < 0:
                raise ValueError('wheel_friction.'+key+' must be finite and nonnegative')
            friction[key] = value
        if friction['rolling'] < friction['lateral']:
            raise ValueError('An omni wheel requires rolling friction >= lateral friction')
        for wheel in config['wheels']:
            joint = joints[wheel['joint']]
            wheel_friction_direction(joint, config['collisions'][joint.find('child').get('link')])
    config['_urdf_file'] = str(source)
    return config


def add_collision(link, spec, urdf=False):
    """Render the same link-local collision for Gazebo and RViz."""
    collision = ET.SubElement(link, 'collision', name=link.get('name')+'_simulation_collision')
    if urdf:
        ET.SubElement(collision, 'origin', xyz=' '.join(map(str, spec['pose'][:3])),
                      rpy=' '.join(map(str, spec['pose'][3:])))
    else:
        ET.SubElement(collision, 'pose').text = ' '.join(map(str, spec['pose']))
    shape = ET.SubElement(ET.SubElement(collision, 'geometry'), spec['shape'])
    dimensions = {'box': ('size',), 'cylinder': ('radius', 'length'), 'mesh': ('uri',)}[spec['shape']]
    for key in dimensions:
        value = ' '.join(map(str, spec[key])) if key == 'size' else str(spec[key])
        if urdf:
            shape.set('filename' if key == 'uri' else key, value)
        else:
            ET.SubElement(shape, key).text = value
    return collision


def render_profile(config, urdf=False):
    if urdf:
        robot = ET.parse(config['_urdf_file']).getroot()
        for link in robot.findall('link'):
            for collision in list(link.findall('collision')):
                link.remove(collision)
            add_collision(link, config['collisions'][link.get('name')], urdf=True)
        if config['base_frame'] != config['base_link']:
            ET.SubElement(robot, 'link', name=config['base_frame'])
            joint = ET.SubElement(robot, 'joint', name='simulation_chassis_frame', type='fixed')
            ET.SubElement(joint, 'parent', link=config['base_frame'])
            ET.SubElement(joint, 'child', link=config['base_link'])
            ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
        for role, frame in config.get('frame_aliases', {}).items():
            source_joint = robot.find("joint[@name='"+config['roles'][role]['joint']+"']")
            parent = source_joint.find('child').get('link')
            ET.SubElement(robot, 'link', name=frame)
            joint = ET.SubElement(robot, 'joint', name='simulation_'+role+'_frame', type='fixed')
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=frame)
            ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
        for frame, parent in config.get('link_frame_aliases', {}).items():
            ET.SubElement(robot, 'link', name=frame)
            joint = ET.SubElement(robot, 'joint', name='simulation_frame_'+frame, type='fixed')
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=frame)
            ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
        ET.indent(robot)
        return ET.tostring(robot, encoding='unicode')
    # Preserve real fixed-link geometry instead of silently losing a sensor's
    # collision when libsdformat lumps it into its moving parent.
    physical = ET.parse(config['_urdf_file']).getroot()
    for joint in physical.findall('joint'):
        if joint.get('type') == 'fixed':
            extension = ET.SubElement(physical, 'gazebo', reference=joint.get('name'))
            ET.SubElement(extension, 'preserveFixedJoint').text = 'true'
    with tempfile.TemporaryDirectory(prefix='lfsim_urdf_') as directory:
        path = Path(directory)/'physical.urdf'
        ET.ElementTree(physical).write(path, encoding='utf-8', xml_declaration=True)
        converted = subprocess.run(['ign', 'sdf', '-p', str(path)],
                                   capture_output=True, text=True, check=True)
    root = ET.fromstring(converted.stdout)
    model = root.find('model')
    if {link.get('name') for link in model.findall('link')} != set(config['collisions']):
        raise ValueError('URDF conversion lost physical links; verify fixed-joint preservation and inertias')
    wheel_directions = {}
    if 'wheel_friction' in config:
        robot = ET.parse(config['_urdf_file']).getroot()
        for wheel in config['wheels']:
            joint = robot.find("joint[@name='"+wheel['joint']+"']")
            child = joint.find('child').get('link')
            wheel_directions[child] = wheel_friction_direction(joint, config['collisions'][child])
    for link in model.findall('link'):
        for collision in list(link.findall('collision')):
            link.remove(collision)
        spec = config['collisions'][link.get('name')]
        collision = add_collision(link, spec)
        ode = ET.SubElement(ET.SubElement(ET.SubElement(collision, 'surface'), 'friction'), 'ode')
        if link.get('name') in wheel_directions:
            friction = config['wheel_friction']
            # fdir1 follows the axle (free roller direction), not a radial
            # wheel vector that would rotate out of the contact plane.
            ET.SubElement(ode, 'mu').text = str(friction['lateral'])
            ET.SubElement(ode, 'mu2').text = str(friction['rolling'])
            ET.SubElement(ode, 'fdir1').text = ' '.join(map(str, wheel_directions[link.get('name')]))
        else:
            for key in ('mu', 'mu2'): ET.SubElement(ode, key).text = '0'
        for visual in link.findall('visual'):
            material = ET.SubElement(visual, 'material')
            for key in ('ambient', 'diffuse'):
                ET.SubElement(material, key).text = ' '.join(map(str, config['color']))
    ET.indent(root)
    return ET.tostring(root, encoding='unicode')
