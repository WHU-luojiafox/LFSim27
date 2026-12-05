"""Body trajectory, checked map-frame exports, and user-facing save services."""
import json
import math
from pathlib import Path

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from tf2_ros import Buffer, TransformListener

from simulator.map_io import atomic_json, export_aligned_map
from simulator.pose_math import matrix


class MappingSession(Node):
    def __init__(self):
        super().__init__('mapping_session')
        self.directory = Path(self.declare_parameter('session_directory', '~/mapping').value).expanduser()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.frame = self.declare_parameter('odom_frame', 'slam_odom').value
        self.target = self.declare_parameter('export_frame', 'map').value
        self.require_alignment = self.declare_parameter('require_alignment', True).value
        self.fix_timeout = self.declare_parameter('fix_timeout', 5.).value
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.native = {}
        self.registration = {}
        self.registration_received = None
        self.exported_source = None
        self.exported = {}
        self.export_error = 'waiting_for_mapping'
        self.trajectory = RosPath()
        self.trajectory.header.frame_id = self.frame
        self.previous = None
        self.export_busy = False
        self.group = ReentrantCallbackGroup()
        self.save_client = self.create_client(Trigger, '/small_glim/save_map', callback_group=self.group)
        self.control_client = self.create_client(SetBool, '/small_glim/set_mapping', callback_group=self.group)
        self.mapping_services = [self.create_service(Trigger, '/mapping/save', self.save, callback_group=self.group),
                         self.create_service(Trigger, '/mapping/finish', self.finish, callback_group=self.group)]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(RosPath, '/mapping/body_path', qos)
        self.status_pub = self.create_publisher(String, '/mapping/status', qos)
        self.subscriptions_ = [
            self.create_subscription(String, '/small_glim/mapping_status', self.receive_native, qos),
            self.create_subscription(String, '/odom_localizer/status', self.receive_registration, 10),
            self.create_subscription(Odometry, '/localization/odometry', self.receive_pose, 10)]
        self.trajectory_file = (self.directory / 'body_trajectory.csv').open('w')
        self.trajectory_file.write('stamp_s,x,y,z,qx,qy,qz,qw\n')
        self.timer = self.create_timer(.5, self.update)

    def receive_native(self, message):
        try:
            self.native = json.loads(message.data)
        except ValueError:
            pass

    def receive_registration(self, message):
        try:
            self.registration = json.loads(message.data)
            self.registration_received = self.get_clock().now()
        except ValueError:
            pass

    def receive_pose(self, message):
        stamp = rclpy.time.Time.from_msg(message.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds / 1.e9
        p, q = message.pose.pose.position, message.pose.pose.orientation
        values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if message.header.frame_id != self.frame or not -.01 <= age <= .5 or not np.isfinite(values).all():
            return
        if self.previous:
            old_stamp, old = self.previous
            dt = (stamp - old_stamp).nanoseconds / 1.e9
            if dt <= 0 or (dt < 1. and np.linalg.norm(values[:3]-old[:3]) < .025
                           and abs(float(np.dot(values[3:], old[3:]))) > math.cos(.025)):
                return
        self.previous = stamp, values
        pose = PoseStamped(header=message.header, pose=message.pose.pose)
        self.trajectory.header = message.header
        self.trajectory.poses.append(pose)
        if len(self.trajectory.poses) > 20000:
            del self.trajectory.poses[:1000]
        self.trajectory_file.write(','.join(map(str, [stamp.nanoseconds/1.e9, *values])) + '\n')
        self.trajectory_file.flush()

    def export(self, source):
        if source == self.exported_source:
            return self.exported
        now = self.get_clock().now()
        fix = self.registration
        age = None if self.registration_received is None else (now-self.registration_received).nanoseconds/1.e9
        if (age is None or not 0 <= age <= 2. or not fix.get('registered')
                or not fix.get('source_fresh') or not 0 <= fix.get('fix_age_s', -1.) <= self.fix_timeout):
            raise ValueError('global_registration_unavailable: raw LIO map is retained')
        metadata = json.loads(Path(source + '.json').read_text())
        if metadata['frame_id'] != self.frame:
            raise ValueError('Unexpected source map frame')
        # The localizer intentionally publishes TF slightly ahead for interpolation.
        # Sample at the current simulation time, rather than treating that future TF as stale.
        tf = self.buffer.lookup_transform(self.target, self.frame, now)
        tf_age = (now-rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds/1.e9
        if not -.01 <= tf_age <= self.fix_timeout:
            raise ValueError('map_to_odom_transform_stale')
        self.exported = export_aligned_map(source, matrix(tf.transform.translation, tf.transform.rotation), self.target,
            {'tf_stamp_s': tf.header.stamp.sec + tf.header.stamp.nanosec/1.e9,
             'fix_age_s': fix.get('fix_age_s'), 'method': 'one rigid map<-slam_odom transform; no loop optimization'})
        self.exported_source = source
        self.export_error = ''
        atomic_json(self.directory / 'latest_map.json', self.exported)
        return self.exported

    def update(self):
        source = self.native.get('saved_path')
        if source and source != self.exported_source and not self.export_busy:
            try:
                self.export(source)
            except Exception as error:
                self.export_error = str(error)
        self.path_pub.publish(self.trajectory)
        status = {'mapping': self.native, 'exported_pcd': self.exported.get('pcd'),
                  'export_frame': self.target, 'export_error': self.export_error,
                  'trajectory_poses': len(self.trajectory.poses), 'session_directory': str(self.directory)}
        self.status_pub.publish(String(data=json.dumps(status)))

    async def invoke(self, client, request, response):
        if not client.service_is_ready():
            response.message = 'Mapping backend service is unavailable'
            return response
        result = await client.call_async(request)
        if not result.success:
            response.message = result.message
            return response
        source = result.message
        self.export_busy = True
        details = {'raw_pcd': source, 'raw_frame': self.frame}
        try:
            details['aligned_pcd'] = self.export(source)['pcd']
            response.success = True
        except Exception as error:
            self.export_error = str(error)
            details['alignment_error'] = str(error)
            response.success = not self.require_alignment
        finally:
            self.export_busy = False
        response.message = json.dumps(details)
        return response

    async def save(self, request, response):
        return await self.invoke(self.save_client, Trigger.Request(), response)

    async def finish(self, request, response):
        return await self.invoke(self.control_client, SetBool.Request(data=False), response)

    def destroy_node(self):
        self.trajectory_file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MappingSession()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
