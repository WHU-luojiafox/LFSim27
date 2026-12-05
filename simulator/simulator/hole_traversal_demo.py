"""Send one real navigation goal and observe the existing automatic HOLE lifecycle."""
from collections import deque
import json
import math

import msgpack
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from interfaces.msg import NavGoal, NavStatus, JointState


def passage_region(filename, point):
    """Read the selected annotated region; no runtime hole detector is involved."""
    with open(filename, 'rb') as stream:
        data = msgpack.unpackb(stream.read(), raw=False)
    resolution = float(data['resolution'])
    terrain = np.frombuffer(data['terrain'], dtype=np.uint8).reshape(data['height'], data['width'])
    direction = np.frombuffer(data['direction'], dtype=np.uint8).reshape(terrain.shape)
    x, y = (math.floor(float(v)/resolution) for v in point)
    if not (0 <= y < terrain.shape[0] and 0 <= x < terrain.shape[1]) or terrain[y, x] != 6:
        raise ValueError('hole_point must lie inside an existing semantic HOLE region')
    pending = deque([(x, y)]); cells = {(x, y)}
    while pending:
        cx, cy = pending.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            qx, qy = cx+dx, cy+dy
            if (qx, qy) not in cells and 0 <= qy < terrain.shape[0] and 0 <= qx < terrain.shape[1] and terrain[qy, qx] == 6:
                cells.add((qx, qy)); pending.append((qx, qy))
    codes = [int(direction[cy, cx]) for cx, cy in cells]
    code = max(set(codes), key=codes.count)
    angle = code/255.*2*math.pi
    axis = np.array([math.cos(angle), math.sin(angle)])
    corners = np.array([(cx+dx, cy+dy) for cx, cy in cells for dx, dy in ((0,0),(1,0),(0,1),(1,1))])*resolution
    along = corners@axis
    return axis, float(along.min()), float(along.max()), cells, resolution


class HoleTraversalDemo(Node):
    def __init__(self):
        super().__init__('hole_traversal_demo')
        self.goal = self.declare_parameter('goal', [16., 1.1]).value
        point = self.declare_parameter('hole_point', [14., 1.1]).value
        filename = self.declare_parameter('semantic_map', '').value
        self.radius = self.declare_parameter('body_radius', .4251).value
        self.tolerance = self.declare_parameter('goal_tolerance', .15).value
        self.settle = self.declare_parameter('settle_seconds', 3.).value
        self.timeout = self.declare_parameter('timeout', 180.).value
        if len(self.goal) != 2 or len(point) != 2 or not all(math.isfinite(v) for v in [*self.goal, *point]):
            raise ValueError('Demo goal and hole_point must be finite x/y pairs')
        if any(not math.isfinite(v) or v <= 0. for v in (self.radius, self.tolerance, self.settle, self.timeout)):
            raise ValueError('Demo distances and timeouts must be finite and positive')
        self.axis, self.entry, self.exit, self.passage_cells, self.resolution = passage_region(filename, point)
        self.buffer = Buffer(node=self); self.listener = TransformListener(self.buffer, self)
        self.stage = 'waiting_ready'; self.reason = ''; self.events = []
        self.ready = False; self.ready_stamp = None; self.stable_since = None
        self.started = None; self.armed = None; self.boot = None; self.at_goal_since = None
        self.control_mode = ''; self.shape = 0; self.transform_state = 0
        self.speed = 0.; self.omega = 0.; self.feedback_stamp = None
        self.folded = False; self.restored = False; self.entered = False
        self.saw_folding = False; self.saw_restoring = False
        self.goal_pub = self.create_publisher(NavGoal, '/decision/nav_goal', 10)
        self.mode_pub = self.create_publisher(String, '/sim/control_mode', 10)
        self.stop_pub = self.create_publisher(TwistStamped, '/sim/manual_cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/sim/hole_demo_status', 10)
        self.subscriptions_ = [
            self.create_subscription(String, '/sim/integration_status', self.integration, 10),
            self.create_subscription(String, '/sim/control_status', self.control, 10),
            self.create_subscription(NavStatus, '/serial_bridge/chassis_status', self.chassis, 10),
            self.create_subscription(JointState, '/serial_bridge/joint_state', self.joints, 10),
        ]
        self.timer = self.create_timer(.1, self.update)

    def seconds(self):
        return self.get_clock().now().nanoseconds/1e9

    def pose(self):
        try:
            transform = self.buffer.lookup_transform('map', 'chassis_link', rclpy.time.Time())
            p = transform.transform.translation
            return np.array([p.x, p.y])
        except Exception:
            return None

    def integration(self, message):
        try:
            data = json.loads(message.data)
            self.ready = bool(data['navigation_ready']); self.ready_stamp = self.seconds()
            if self.stage not in ('complete', 'failed'):
                if not self.ready: self.reason = ','.join(data.get('reasons', []))
                elif self.stage in ('waiting_ready', 'arming'): self.reason = ''
        except (ValueError, KeyError, TypeError):
            self.ready = False

    def control(self, message):
        try: self.control_mode = json.loads(message.data)['mode']
        except (ValueError, KeyError, TypeError): pass

    def chassis(self, message):
        self.transform_state = message.transform_state
        self.speed = math.hypot(message.vx, message.vy); self.omega = message.omega
        self.feedback_stamp = self.seconds()
        if self.stage == 'navigating':
            self.saw_folding |= message.transform_state == 3
            self.saw_restoring |= message.transform_state == 5

    def event(self, name, position):
        self.events.append({'event': name, 'sim_time': self.seconds(), 'position': position.tolist()})
        self.get_logger().info('HOLE DEMO '+json.dumps(self.events[-1]))

    def joints(self, message):
        self.shape = message.transformed
        if self.stage != 'navigating': return
        position = self.pose()
        if position is None: return
        along = float(position@self.axis)
        if self.shape == 3 and not self.folded:
            if not self.saw_folding or along+self.radius > self.entry+.02:
                self.finish(False, 'Fold completed after the body reached the annotated passage')
                return
            self.folded = True; self.event('folded_before_entry', position)
        if self.shape == 4 and self.folded and self.saw_restoring and not self.restored:
            if along-self.radius < self.exit-.02:
                self.finish(False, 'Restoration completed before the full body cleared the passage')
                return
            self.restored = True; self.event('restored_after_exit', position)

    def stop(self):
        self.mode_pub.publish(String(data='manual'))
        stop = TwistStamped(); stop.header.stamp = self.get_clock().now().to_msg()
        stop.header.frame_id = 'chassis_link'; self.stop_pub.publish(stop)

    def finish(self, success, reason):
        self.stage = 'complete' if success else 'failed'; self.reason = reason
        self.stop()
        self.get_logger().info('HOLE DEMO '+self.stage+': '+reason)

    def update(self):
        now = self.seconds(); position = self.pose()
        if not now: return
        if self.boot is None: self.boot = now
        fresh_ready = self.ready and self.ready_stamp is not None and 0 <= now-self.ready_stamp <= .5
        fresh_feedback = self.feedback_stamp is not None and 0 <= now-self.feedback_stamp <= .3
        if self.stage == 'waiting_ready':
            ready = fresh_ready and fresh_feedback and self.shape == 4 and self.transform_state == 4 and position is not None
            if not ready: self.stable_since = None
            elif self.stable_since is None: self.stable_since = now
            elif now-self.stable_since >= self.settle and self.goal_pub.get_subscription_count():
                # Reverse the annotation axis for a goal on the other side.
                if float((np.asarray(self.goal)-position)@self.axis) < 0:
                    self.axis = -self.axis; self.entry, self.exit = -self.exit, -self.entry
                if float(position@self.axis)+self.radius > self.entry:
                    self.finish(False, 'Demo spawn must put the full body outside the selected HOLE')
                else:
                    self.mode_pub.publish(String(data='auto')); self.armed = now; self.stage = 'arming'
            if now-self.boot > 60. and self.stage == 'waiting_ready':
                self.finish(False, 'Readiness timeout: '+self.reason)
        elif self.stage == 'arming':
            if self.control_mode == 'auto' and fresh_ready and position is not None:
                self.goal_pub.publish(NavGoal(x=float(self.goal[0]), y=float(self.goal[1]), fixed=True))
                self.started = now; self.stage = 'navigating'; self.reason = ''
                self.event('navigation_goal_sent', position)
            elif now-self.armed > 2.: self.finish(False, 'Automatic control was not armed')
        elif self.stage == 'navigating':
            if self.control_mode != 'auto': self.finish(False, 'Automatic replay stopped: '+
                (self.reason if not fresh_ready and self.reason else 'manual takeover'))
            elif not fresh_ready or not fresh_feedback or position is None:
                self.finish(False, 'Navigation feedback became unavailable')
            elif now-self.started > self.timeout: self.finish(False, 'Traversal timeout')
            elif self.transform_state == 6: self.finish(False, 'Mechanism fault')
            else:
                along = float(position@self.axis)
                cell = tuple(math.floor(float(v)/self.resolution) for v in position)
                if cell in self.passage_cells and self.shape == 3 and not self.entered:
                    self.entered = True; self.event('entered_selected_hole_folded', position)
                if self.entry < along+self.radius and along-self.radius < self.exit and self.shape != 3:
                    self.finish(False, 'The body entered the selected HOLE without confirmed folded feedback')
                elif np.linalg.norm(position-self.goal) <= self.tolerance and self.restored and self.transform_state == 4 and self.speed <= .02 and abs(self.omega) <= .03:
                    if not self.entered: self.finish(False, 'The route bypassed the selected HOLE')
                    elif self.at_goal_since is None: self.at_goal_since = now
                    elif now-self.at_goal_since >= .5:
                        self.event('goal_reached_restored', position); self.finish(True, 'Automatic fold, traversal and restoration verified')
                else: self.at_goal_since = None
        status = {'stage': self.stage, 'reason': self.reason, 'navigation_ready': fresh_ready,
                  'position': position.tolist() if position is not None else None,
                  'shape': self.shape, 'transform_state': self.transform_state,
                  'folded_before_entry': self.folded, 'entered_selected_hole': self.entered,
                  'restored_after_exit': self.restored,
                  'events': self.events}
        self.status_pub.publish(String(data=json.dumps(status)))


def main():
    rclpy.init(); node = HoleTraversalDemo()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.stop()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
