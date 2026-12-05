"""Read native mapping checkpoints and export an explicitly aligned XYZ PCD."""
import hashlib
import json
import os
from pathlib import Path

import numpy as np


def atomic_json(path, data):
    path = Path(path)
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('w') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


def read_xyz_pcd(path):
    with Path(path).open('rb') as stream:
        header = {}
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('PCD has no DATA header')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        fields = header['FIELDS']
        count = int(header.get('POINTS', header['WIDTH'])[0])
        if header['DATA'] == ['binary']:
            counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
            types = {'F': 'f', 'I': 'i', 'U': 'u'}
            formats = ['<' + types[t] + s for t, s in zip(header['TYPE'], header['SIZE'])]
            dtype = np.dtype([(f'f{i}', f, (c,)) for i, (f, c) in enumerate(zip(formats, counts))])
            data = np.frombuffer(stream.read(), dtype=dtype, count=count)
            points = np.column_stack([data[f'f{fields.index(k)}'][:, 0] for k in ('x', 'y', 'z')])
        elif header['DATA'] == ['ascii']:
            data = np.loadtxt(stream, ndmin=2)
            points = data[:, [fields.index(k) for k in ('x', 'y', 'z')]]
        else:
            raise ValueError('Expected binary or ASCII XYZ PCD')
    if len(points) != count or not np.isfinite(points).all():
        raise ValueError('Incomplete or nonfinite PCD')
    return points


def write_xyz_pcd(path, points, frame):
    path = Path(path)
    points = np.ascontiguousarray(points, dtype='<f4')
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('Expected finite N x 3 points')
    header = (f'# .PCD v0.7\n# frame_id {frame}\nVERSION 0.7\nFIELDS x y z\n'
              f'SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\n'
              f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n')
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(points.tobytes())
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


def export_aligned_map(source, transform, target_frame, alignment):
    source = Path(source)
    metadata = json.loads(Path(str(source) + '.json').read_text())
    transform = np.asarray(transform, dtype=float)
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1])
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1.e-6)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1., atol=1.e-6)):
        raise ValueError('Expected a finite rigid transform')
    points = read_xyz_pcd(source)
    target = source.parent.parent / (source.stem + '_' + target_frame + '.pcd')
    write_xyz_pcd(target, points @ transform[:3, :3].T + transform[:3, 3], target_frame)
    metadata.update({'source_pcd': str(source), 'source_frame': metadata['frame_id'],
                     'frame_id': target_frame, 'pcd': str(target),
                     'T_target_source': transform.tolist(), 'alignment': alignment,
                     'sha256': hashlib.sha256(target.read_bytes()).hexdigest()})
    atomic_json(str(target) + '.json', metadata)
    link = target.parent / ('mapping_' + target_frame + '.pcd.tmp')
    link.unlink(missing_ok=True)
    link.symlink_to(target.name)
    link.replace(target.parent / ('mapping_' + target_frame + '.pcd'))
    atomic_json(target.parent / ('mapping_' + target_frame + '.json'), metadata)
    return metadata
