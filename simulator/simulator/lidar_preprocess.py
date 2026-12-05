"""Prepare instantaneous Gazebo scans for small_glim without changing raw data."""
import time
import json
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import String
from simulator.pose_math import matrix


def collision_shapes(model):
    """Link-local convex collisions, using the same checked geometry as Gazebo."""
    import xml.etree.ElementTree as ET
    from description.imported import resolve_resource
    from description.inspection import stl_vertices, convex_planes, pose_matrix
    shapes = {}
    for link, spec in model['collisions'].items():
        pose = pose_matrix(ET.Element('origin', xyz=' '.join(map(str, spec['pose'][:3])),
                                      rpy=' '.join(map(str, spec['pose'][3:]))))
        shape = dict(spec)
        if spec['shape'] == 'mesh':
            points = stl_vertices(resolve_resource(spec['uri']))
            shape['planes'] = convex_planes(points)
            shape['lo'], shape['hi'] = points.min(axis=0), points.max(axis=0)
        shapes[link] = (pose, shape)
    return shapes


def inside_collision(points, shape, padding):
    if shape['shape'] == 'box':
        return np.all(np.abs(points) <= np.asarray(shape['size']) / 2. + padding, axis=-1)
    if shape['shape'] == 'cylinder':
        return ((np.linalg.norm(points[..., :2], axis=-1) <= shape['radius'] + padding)
                & (np.abs(points[..., 2]) <= shape['length'] / 2. + padding))
    normals, offsets = shape['planes']
    inside = np.all((points >= shape['lo']-padding) & (points <= shape['hi']+padding), axis=-1)
    inside[inside] = np.all(points[inside] @ normals.T + offsets <= padding, axis=-1)
    return inside


def prepare_scan(source, body_lidar=None, self_bounds=None, self_masks=None, padding=.005, statistics=None):
    """Remove nonfinite returns and row padding, preserve fields, add zero times."""
    fields = {field.name: field for field in source.fields}
    formats = {PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8'}
    endian = '>' if source.is_bigendian else '<'
    for name in ('x', 'y', 'z'):
        field = fields.get(name)
        if (field is None or field.datatype not in formats or field.count != 1
                or field.offset + np.dtype(formats[field.datatype]).itemsize > source.point_step):
            raise ValueError('Expected valid floating-point xyz fields')
    if (source.point_step <= 0 or source.row_step < source.width * source.point_step
            or len(source.data) < source.height * source.row_step):
        raise ValueError('Invalid point cloud buffer layout')
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [endian + formats[fields[k].datatype] for k in ('x', 'y', 'z')],
                      'offsets': [fields[k].offset for k in ('x', 'y', 'z')],
                      'itemsize': source.point_step})
    xyz = np.ndarray((source.height, source.width), dtype=dtype, buffer=source.data,
                     strides=(source.row_step, source.point_step))
    valid = np.isfinite(xyz['x']) & np.isfinite(xyz['y']) & np.isfinite(xyz['z'])
    finite_points = int(np.count_nonzero(valid))
    if self_masks is not None:
        coordinates = np.stack([xyz[k] for k in ('x', 'y', 'z')], axis=-1)
        coordinates = np.where(np.isfinite(coordinates), coordinates, 0.)
        for sensor_collision, shape in self_masks:
            local = (coordinates-sensor_collision[:3, 3]) @ sensor_collision[:3, :3]
            valid &= ~inside_collision(local, shape, padding)
    elif body_lidar is not None and self_bounds is not None:
        coordinates = np.stack([xyz[k] for k in ('x','y','z')],axis=-1)
        coordinates = np.where(np.isfinite(coordinates),coordinates,0.)
        positioned = coordinates@body_lidar[:3,:3].T+body_lidar[:3,3]
        radius,zmin,zmax = self_bounds
        interior = (np.hypot(positioned[...,0],positioned[...,1])<radius) & (positioned[...,2]>zmin) & (positioned[...,2]<zmax)
        valid &= ~interior
    records = np.ndarray((source.height, source.width), dtype=f'V{source.point_step}',
                         buffer=source.data, strides=(source.row_step, source.point_step))
    kept = records[valid]
    if statistics is not None:
        statistics.update(input_points=source.height*source.width, finite_points=finite_points,
                          removed_self_points=finite_points-len(kept), output_points=len(kept))
    output = PointCloud2()
    output.header = source.header
    output.height, output.width = 1, len(kept)
    output.is_bigendian, output.is_dense = source.is_bigendian, True
    # This sensor samples a whole scan at one simulation instant. Supplying zero
    # times prevents TimeKeeper from inventing a scan trajectory from point order.
    output.fields = [f for f in source.fields if f.name not in ('t', 'time', 'timestamp', 'time_stamp')]
    output.fields.append(PointField(name='time', offset=source.point_step,
                                    datatype=PointField.FLOAT32, count=1))
    output.point_step = source.point_step + 4
    output.row_step = output.width * output.point_step
    payload = np.zeros((len(kept), output.point_step), dtype=np.uint8)
    payload[:, :source.point_step] = kept.view(np.uint8).reshape(-1, source.point_step)
    output.data = payload.tobytes()
    return output


class LidarForSlam(Node):
    def __init__(self):
        super().__init__('lidar_for_slam')
        source = self.declare_parameter('input_topic', '/sim/points').value
        target = self.declare_parameter('output_topic', '/sim/slam_points').value
        self.publisher = self.create_publisher(PointCloud2, target, 5)
        self.statistics_pub = self.create_publisher(String, '/sim/lidar_preprocess_status', 10)
        self.subscription = self.create_subscription(PointCloud2, source, self.process,
                                                       qos_profile_sensor_data)
        self.filter_self = self.declare_parameter('self_filter',False).value
        model_uri = self.declare_parameter('self_model_config', '').value
        self.padding = self.declare_parameter('self_padding', .005).value
        if not np.isfinite(self.padding) or self.padding < 0.:
            raise ValueError('self_padding must be finite and nonnegative')
        self.collisions = None
        if self.filter_self and model_uri:
            from description.imported import resolve_resource
            from description.model import load_config
            self.collisions = collision_shapes(load_config(resolve_resource(model_uri)))
        self.body = self.declare_parameter('body_frame','chassis_link').value
        self.bounds = [self.declare_parameter(key,value).value for key,value in
                       [('self_radius',.45),('self_z_min',-.17),('self_z_max',.32)]]
        self.pending = deque(maxlen=20)
        if self.filter_self:
            self.buffer = Buffer(node=self); self.listener = TransformListener(self.buffer,self)
            self.timer = self.create_timer(.01,self.drain)
        self.last_warning = 0.

    def process(self, message):
        if self.filter_self:
            self.pending.append(message);self.drain();return
        self.publish_scan(message)

    def drain(self):
        while self.pending:
            message = self.pending[0];stamp = rclpy.time.Time.from_msg(message.header.stamp)
            if (self.get_clock().now()-stamp).nanoseconds/1e9>1.:
                self.pending.popleft();continue
            if self.collisions is not None:
                if not all(self.buffer.can_transform(message.header.frame_id, link, stamp)
                           for link in self.collisions): break
                self.pending.popleft()
                masks = []
                for link, (pose, shape) in self.collisions.items():
                    tf = self.buffer.lookup_transform(message.header.frame_id, link, stamp).transform
                    masks.append((matrix(tf.translation, tf.rotation) @ pose, shape))
                self.publish_scan(message, masks=masks)
                continue
            if not self.buffer.can_transform(self.body,message.header.frame_id,stamp):break
            self.pending.popleft()
            transform = self.buffer.lookup_transform(self.body,message.header.frame_id,stamp).transform
            self.publish_scan(message,matrix(transform.translation,transform.rotation))

    def publish_scan(self,message,transform=None,masks=None):
        try:
            started = time.monotonic()
            statistics = {}
            output = prepare_scan(message,transform,self.bounds,masks,self.padding,statistics)
            stamp = rclpy.time.Time.from_msg(message.header.stamp)
            statistics.update(stamp_s=stamp.nanoseconds/1e9, frame=message.header.frame_id,
                              input_age_s=(self.get_clock().now()-stamp).nanoseconds/1e9,
                              processing_wall_s=time.monotonic()-started,
                              self_filter=bool(self.filter_self), pending_scans=len(self.pending))
            self.statistics_pub.publish(String(data=json.dumps(statistics)))
            if output.width:
                self.publisher.publish(output)
        except (ValueError, TypeError) as error:
            if time.monotonic() - self.last_warning > 2.:
                self.get_logger().warning('Rejected invalid scan: ' + str(error))
                self.last_warning = time.monotonic()


def main():
    rclpy.init()
    node = LidarForSlam()
    try:   
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
