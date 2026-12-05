"""Inspect the imported robot assets without enabling uncalibrated mechanisms."""
import argparse
import json
import math
import itertools
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from description.imported import resolve_resource
from description.model import load_config, render


def pose_matrix(origin):
    matrix = np.eye(4)
    if origin is None:
        return matrix
    matrix[:3, 3] = [float(x) for x in origin.get('xyz', '0 0 0').split()]
    r, p, y = [float(x) for x in origin.get('rpy', '0 0 0').split()]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    matrix[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                      [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    return matrix


def stl_vertices(path):
    with path.open('rb') as stream:
        header = stream.read(84)
    count = int.from_bytes(header[80:84], 'little')
    if len(header) == 84 and path.stat().st_size == 84+50*count:
        dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        return np.memmap(path, mode='r', dtype=dtype, offset=84, shape=(count,))['vertices'].reshape(-1, 3)
    vertices = []
    for line in path.read_text().splitlines():
        values = line.split()
        if values and values[0] == 'vertex':
            vertices.append([float(x) for x in values[1:]])
    if not vertices or len(vertices) % 3:
        raise ValueError('Invalid STL geometry: '+str(path))
    return np.asarray(vertices)


def joint_transforms(robot, positions=None):
    """Actual URDF forward kinematics, including fixed sensor mounts."""
    positions = positions or {}
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    result = {}

    def visit(name, pending=None):
        if name in result:
            return result[name]
        pending = set() if pending is None else pending
        if name in pending:
            raise ValueError('Cycle in imported URDF')
        if name not in joints:
            value = np.eye(4)
        else:
            joint = joints[name]
            motion = np.eye(4)
            if joint.get('type') in ('continuous', 'revolute'):
                angle = float(positions.get(joint.get('name'), 0.))
                axis = np.array([float(x) for x in joint.find('axis').get('xyz').split()])
                axis /= np.linalg.norm(axis)
                x, y, z = axis
                cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                motion[:3, :3] = np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)
            value = visit(joint.find('parent').get('link'), pending | {name}) @ pose_matrix(joint.find('origin')) @ motion
        result[name] = value
        return value

    for link in robot.findall('link'):
        visit(link.get('name'))
    return result


def collision_envelope(config, transforms):
    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    per_link = {}
    for name, spec in config['collisions'].items():
        pose = pose_matrix(ET.Element('origin', xyz=' '.join(map(str, spec['pose'][:3])),
                                      rpy=' '.join(map(str, spec['pose'][3:]))))
        transform = transforms[name] @ pose
        if spec['shape'] == 'cylinder':
            # Analytic support avoids the oversized rotated cylinder AABB corners.
            rotation = transform[:3, :3]
            extent = spec['radius']*np.linalg.norm(rotation[:, :2], axis=1)+spec['length']/2*np.abs(rotation[:, 2])
            lo, hi = transform[:3, 3]-extent, transform[:3, 3]+extent
        else:
            points = (stl_vertices(resolve_resource(spec['uri'])) if spec['shape'] == 'mesh' else
                      np.array(list(itertools.product(*[(-s/2, s/2) for s in spec['size']]))))
            positioned = points @ transform[:3, :3].T + transform[:3, 3]
            lo, hi = positioned.min(axis=0), positioned.max(axis=0)
        lower, upper = np.minimum(lower, lo), np.maximum(upper, hi)
        per_link[name] = [lo.tolist(), hi.tolist()]
    return {'bounds_m': [lower.tolist(), upper.tolist()], 'size_m': (upper-lower).tolist(),
            'height_m': float(upper[2]-lower[2]), 'per_link_bounds_m': per_link}


def visual_envelope(robot, transforms):
    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    for link in robot.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            scale = np.array([float(x) for x in mesh.get('scale', '1 1 1').split()])
            points = stl_vertices(resolve_resource(mesh.get('filename')))
            transform = transforms[link.get('name')] @ pose_matrix(visual.find('origin'))
            for start in range(0, len(points), 100000):
                chunk = np.asarray(points[start:start+100000], dtype=float)*scale
                positioned = chunk @ transform[:3, :3].T + transform[:3, 3]
                lower, upper = np.minimum(lower, positioned.min(axis=0)), np.maximum(upper, positioned.max(axis=0))
    return {'bounds_m': [lower.tolist(), upper.tolist()], 'size_m': (upper-lower).tolist(),
            'height_m': float(upper[2]-lower[2])}


def convex_planes(points):
    triangles = np.asarray(points, dtype=float).reshape(-1, 3, 3)
    vertices, inverse = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    if (counts != 2).any():
        raise ValueError('Generated collision hull must be a closed manifold')
    normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    if (lengths < 1e-14).any():
        raise ValueError('Degenerate collision hull facet')
    normals /= lengths[:, None]
    offset = -np.sum(normals*triangles[:, 0], axis=1)
    if np.max(vertices @ normals.T + offset) > 2e-5:
        raise ValueError('Generated collision mesh must have outward convex facets')
    # Coplanar triangulation can give many equivalent halfspaces.
    planes = np.unique(np.round(np.column_stack((normals, offset)), 10), axis=0)
    return planes[:, :3], planes[:, 3]


def inspect(config):
    robot = ET.parse(config['_urdf_file']).getroot()
    links = {n.get('name'): n for n in robot.findall('link')}
    joints = {n.get('name'): n for n in robot.findall('joint')}
    children = {n.find('child').get('link'): n for n in joints.values()}
    transforms = {}

    def transform(name, pending=None):
        if name in transforms:
            return transforms[name]
        pending = set() if pending is None else pending
        if name in pending:
            raise ValueError('Cycle in imported URDF')
        if name not in children:
            if name != config['base_link']:
                raise ValueError('Disconnected imported link: '+name)
            value = np.eye(4)
        else:
            joint = children[name]
            value = transform(joint.find('parent').get('link'), pending | {name}) @ pose_matrix(joint.find('origin'))
        transforms[name] = value
        return value

    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    local_bounds, inertias, collision_checks = {}, {}, {}
    mass, triangles = 0., 0
    errors = []
    for name, link in links.items():
        inertial = link.find('inertial')
        if inertial is None:
            raise ValueError('Physical link has no inertia: '+name)
        weight = float(inertial.find('mass').get('value'))
        terms = inertial.find('inertia').attrib
        tensor = np.array([[float(terms['ixx']), float(terms['ixy']), float(terms['ixz'])],
                           [float(terms['ixy']), float(terms['iyy']), float(terms['iyz'])],
                           [float(terms['ixz']), float(terms['iyz']), float(terms['izz'])]])
        eigen = np.linalg.eigvalsh(tensor)
        valid = bool(math.isfinite(weight) and weight > 0 and np.isfinite(eigen).all()
                     and eigen[0] > 0 and eigen[-1] <= eigen[0]+eigen[1]+1e-8)
        if not valid:
            errors.append('Invalid physical inertia: '+name)
        inertias[name] = dict(mass_kg=weight, principal_inertias=eigen.tolist(), valid=valid)
        mass += weight
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        spec = config['collisions'][name]
        collision_pose = pose_matrix(ET.Element('origin', xyz=' '.join(map(str, spec['pose'][:3])),
                                               rpy=' '.join(map(str, spec['pose'][3:]))))
        planes = convex_planes(stl_vertices(resolve_resource(spec['uri']))) if spec['shape'] == 'mesh' else None
        maximum_outside = -float('inf')
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                raise ValueError('Expected an imported STL visual on '+name)
            vertices = stl_vertices(resolve_resource(mesh.get('filename')))
            triangles += len(vertices)//3
            scale = np.array([float(x) for x in mesh.get('scale', '1 1 1').split()])
            local = pose_matrix(visual.find('origin'))
            world = transform(name) @ local
            for start in range(0, len(vertices), 100000):
                chunk = np.asarray(vertices[start:start+100000], dtype=float)*scale
                if not np.isfinite(chunk).all():
                    raise ValueError('Non-finite mesh vertices: '+name)
                positioned = chunk @ local[:3, :3].T + local[:3, 3]
                lo, hi = np.minimum(lo, positioned.min(axis=0)), np.maximum(hi, positioned.max(axis=0))
                collision_points = (positioned-collision_pose[:3, 3]) @ collision_pose[:3, :3]
                if planes is not None:
                    # Check every visual vertex, not only the link's axis-aligned box.
                    for offset in range(0, len(collision_points), 12000):
                        distances = collision_points[offset:offset+12000] @ planes[0].T + planes[1]
                        maximum_outside = max(maximum_outside, float(np.max(distances)))
                elif spec['shape'] == 'box':
                    maximum_outside = max(maximum_outside, float(np.max(np.abs(collision_points)-np.asarray(spec['size'])/2)))
                else:
                    maximum_outside = max(maximum_outside,
                        float(np.max(np.linalg.norm(collision_points[:, :2], axis=1)-spec['radius'])),
                        float(np.max(np.abs(collision_points[:, 2])-spec['length']/2)))
                positioned = chunk @ world[:3, :3].T + world[:3, 3]
                lower, upper = np.minimum(lower, positioned.min(axis=0)), np.maximum(upper, positioned.max(axis=0))
        if not np.isfinite(lo).all():
            raise ValueError('Missing visual mesh on '+name)
        local_bounds[name] = [lo.tolist(), hi.tolist()]
        collision_checks[name] = {'shape': spec['shape'], 'max_visual_vertex_outside_m': maximum_outside,
                                 'covers_visual_vertices': maximum_outside <= 2e-5}
        if maximum_outside > 2e-5:
            errors.append('Visual mesh exceeds collision geometry: '+name)
    roles = {}
    for role, definition in config['roles'].items():
        joint = joints[definition['joint']]
        axis = np.array([float(x) for x in joint.find('axis').get('xyz').split()])
        child = joint.find('child').get('link')
        limit = joint.find('limit')
        roles[role] = {**definition, 'parent': joint.find('parent').get('link'), 'child': child,
                       'frame': config.get('frame_aliases', {}).get(role),
                       'axis_in_base_at_zero': (transform(child)[:3, :3] @ axis).tolist(),
                       'urdf_limits_rad': [float(limit.get('lower')), float(limit.get('upper'))]
                       if limit is not None else None}
    runtime = ET.fromstring(render(config, urdf=True))
    for role, frame in config.get('frame_aliases', {}).items():
        fixed = runtime.find("joint[@name='simulation_"+role+"_frame']")
        if fixed is None or fixed.find('parent').get('link') != roles[role]['child']:
            errors.append('Incorrect semantic frame alias: '+role)
    for frame, parent in config.get('link_frame_aliases', {}).items():
        fixed = runtime.find("joint[@name='simulation_frame_"+frame+"']")
        if fixed is None or fixed.find('parent').get('link') != parent:
            errors.append('Incorrect physical-link frame alias: '+frame)

    pose_envelopes = {'zero': {'visual': {'bounds_m': [lower.tolist(), upper.tolist()],
                                           'height_m': float(upper[2]-lower[2])},
                               'collision': collision_envelope(config, joint_transforms(robot))}}
    fold_sweep = []
    if all(config['calibration'].get(k) is not None for k in ('fold_up', 'fold_down')):
        for label, key in (('restored', 'fold_up'), ('folded', 'fold_down')):
            values = {config['roles'][role]['joint']: value for role, value in config['calibration'][key].items()}
            matrices = joint_transforms(robot, values)
            pose_envelopes[label] = {'visual': visual_envelope(robot, matrices),
                                     'collision': collision_envelope(config, matrices)}
        for fraction in np.linspace(0., 1., 17):
            values = {definition['joint']: (1-fraction)*config['calibration']['fold_up'][role]+
                      fraction*config['calibration']['fold_down'][role] for role, definition in config['roles'].items()}
            envelope = collision_envelope(config, joint_transforms(robot, values))
            fold_sweep.append({'fraction': float(fraction), 'height_m': envelope['height_m'],
                               'bounds_m': envelope['bounds_m']})

    unknown = []
    def collect(value, prefix='calibration'):
        for key, entry in value.items():
            name = prefix+'.'+key
            if isinstance(entry, dict):
                collect(entry, name)
            elif entry is None:
                unknown.append(name)
    collect(config['calibration'])
    return {'model_valid': not errors, 'errors': errors, 'profile': config['type'],
            'physical_links': len(links), 'movable_joints': sum(j.get('type') != 'fixed' for j in joints.values()),
            'total_mass_kg': mass, 'visual_triangles': triangles,
            'zero_pose_visual_bounds_m': [lower.tolist(), upper.tolist()],
            'zero_pose_visual_size_m': (upper-lower).tolist(), 'link_local_bounds_m': local_bounds,
            'inertias': inertias, 'roles': roles, 'unknown_calibration': unknown,
            'simulation_sensors': config.get('sensors', {}),
            'collision_vertex_coverage': collision_checks, 'pose_envelopes': pose_envelopes,
            'collision_fold_sweep': fold_sweep,
            'scope': 'Static model and resource inspection; does not certify full joint travel or hardware calibration'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-config', default='package://description/config/desktop_robot.yaml')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    try:
        result = inspect(load_config(resolve_resource(args.model_config)))
    except (ValueError, OSError, ET.ParseError) as error:
        parser.exit(2, 'Model inspection failed: '+str(error)+'\n')
    if args.output:
        args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if not result['model_valid']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
