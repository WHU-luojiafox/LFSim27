"""Convert LIO sensor pose into body pose using measured joint TF at acquisition."""
from collections import deque
import json
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from tf2_ros import TransformException
from simulator.pose_math import matrix, body_from_sensor, fill_pose


class LocalizationBody(Node):
    def __init__(self):
        super().__init__('localization_body')
        self.body = self.declare_parameter('body_frame', 'chassis_link').value
        self.sensor = self.declare_parameter('sensor_frame', 'lidar_imu_link').value
        self.odom = self.declare_parameter('odom_frame', 'slam_odom').value
        self.max_age = self.declare_parameter('max_age', .5).value
        self.max_linear_speed = self.declare_parameter('max_linear_speed', 3.).value
        self.max_angular_speed = self.declare_parameter('max_angular_speed', 2.).value
        self.discontinuity = False
        self.buffer = Buffer(node=self); self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.publisher = self.create_publisher(Odometry, '/localization/odometry', 10)
        self.status = self.create_publisher(String, '/localization/status', 10)
        self.subscription = self.create_subscription(Odometry, '/small_glim/odometry', self.receive, 10)
        self.pending = deque(maxlen=30); self.last_stamp = None; self.previous = None
        self.reason = 'waiting_for_lio'; self.timer = self.create_timer(.01, self.process)
        self.last_processing_age = None
        self.status_timer = self.create_timer(.2, self.publish_status)

    def receive(self, message):
        if message.header.frame_id != self.odom or message.child_frame_id != self.sensor:
            self.reason = 'invalid_lio_frame'; return
        self.pending.append(message)

    def process(self):
        if self.discontinuity:
            self.pending.clear()
            return
        while self.pending:
            message = self.pending[0]; stamp = rclpy.time.Time.from_msg(message.header.stamp)
            age = (self.get_clock().now()-stamp).nanoseconds/1e9
            if age > self.max_age or age < -.01:
                self.pending.popleft(); self.reason = 'lio_stale_or_future'; continue
            if not self.buffer.can_transform(self.body, self.sensor, stamp):
                if self.last_stamp is None: self.reason = 'joint_tf_unavailable'
                break
            self.pending.popleft()
            if self.last_stamp is not None and stamp <= self.last_stamp:
                if stamp < self.last_stamp:
                    self.previous = None; self.last_stamp = None
                continue
            try:
                mount = self.buffer.lookup_transform(self.body, self.sensor, stamp).transform
                pose = message.pose.pose
                transform = body_from_sensor(matrix(pose.position, pose.orientation),
                                             matrix(mount.translation, mount.rotation))
                if self.previous is not None and self.last_stamp is not None:
                    dt = (stamp-self.last_stamp).nanoseconds/1e9
                    if not continuous_pose(self.previous, transform, dt,
                                           self.max_linear_speed, self.max_angular_speed):
                        self.discontinuity = True
                        self.reason = 'lio_discontinuity'
                        self.get_logger().error('LIO body pose discontinuity: TF publication stopped; relocalize before restarting localization_body')
                        continue
                output = Odometry(); output.header = message.header; output.child_frame_id = self.body
                fill_pose(transform, output.pose.pose.position, output.pose.pose.orientation)
                if self.previous is not None and self.last_stamp is not None:
                    dt = (stamp-self.last_stamp).nanoseconds/1e9
                    if 0 < dt < self.max_age:
                        velocity = transform[:3, :3].T@(transform[:3, 3]-self.previous[:3, 3])/dt
                        delta = self.previous[:3, :3].T@transform[:3, :3]
                        omega = np.array([delta[2, 1]-delta[1, 2], delta[0, 2]-delta[2, 0],
                                          delta[1, 0]-delta[0, 1]])/(2*dt)
                        output.twist.twist.linear.x, output.twist.twist.linear.y, output.twist.twist.linear.z = map(float, velocity)
                        output.twist.twist.angular.x, output.twist.twist.angular.y, output.twist.twist.angular.z = map(float, omega)
                tf = TransformStamped(); tf.header = output.header; tf.child_frame_id = self.body
                fill_pose(transform, tf.transform.translation, tf.transform.rotation)
                self.broadcaster.sendTransform(tf); self.publisher.publish(output)
                self.last_processing_age = age
                self.previous = transform; self.last_stamp = stamp; self.reason = 'ready'
            except (ValueError, RuntimeError, TransformException) as error:
                self.reason = 'invalid_lio_pose'
                self.get_logger().warning(str(error))

    def publish_status(self):
        age = None if self.last_stamp is None else (self.get_clock().now()-self.last_stamp).nanoseconds/1e9
        ready = not self.discontinuity and age is not None and -.01 <= age <= self.max_age and self.reason == 'ready'
        self.status.publish(String(data=json.dumps({'ready': ready, 'reason': self.reason if self.discontinuity or ready or age is None else 'lio_stale',
            'stamp_s': None if self.last_stamp is None else self.last_stamp.nanoseconds/1e9,
            'age_s': age, 'processing_input_age_s': self.last_processing_age, 'pending_odometry': len(self.pending), 'odom_frame': self.odom, 'body_frame': self.body})))


def continuous_pose(previous, current, dt, linear_limit, angular_limit):
    if not np.all(np.isfinite(current)) or dt <= 0.:
        return False
    distance = np.linalg.norm(current[:3, 3]-previous[:3, 3])
    rotation = previous[:3, :3].T @ current[:3, :3]
    angle = np.arccos(np.clip((np.trace(rotation)-1.)/2., -1., 1.))
    return distance <= linear_limit*dt+.02 and angle <= angular_limit*dt+.02


def main():
    rclpy.init(); node = LocalizationBody()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
