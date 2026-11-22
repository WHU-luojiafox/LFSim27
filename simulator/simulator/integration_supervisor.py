"""Explicit readiness for localization, perception, semantic maps and navigation."""
import json
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from interfaces.msg import CostMaps, NavigationExecutionStatus
from std_msgs.msg import String, Bool
from tf2_ros import Buffer, TransformListener


class IntegrationSupervisor(Node):
    def __init__(self):
        super().__init__('integration_supervisor')
        self.mode = self.declare_parameter('localization', 'lio').value
        self.pose_timeout = self.declare_parameter('pose_timeout', .5).value
        self.perception_timeout = self.declare_parameter('perception_timeout', 1.).value
        self.feedback_timeout = self.declare_parameter('feedback_timeout', .3).value
        self.fix_timeout = self.declare_parameter('global_fix_timeout', 5.).value
        self.require_drive = self.declare_parameter('require_drive_status', False).value
        self.state = {}; self.received = {}; self.pose = None; self.cost_stamp = None
        self.buffer = Buffer(node=self); self.listener = TransformListener(self.buffer,self)
        self.subscriptions_ = []
        for key, topic in [('localization','/localization/status'), ('registration','/odom_localizer/status'),
                           ('perception','/map_server/status'), ('robot','/sim/model_status'),
                           ('drive','/sim/drive_status'), ('control','/sim/control_status')]:
            self.subscriptions_.append(self.create_subscription(String,topic,
                lambda m,k=key:self.receive(k,m),10))
        self.pose_sub = self.create_subscription(Odometry,'/sim/odom' if self.mode=='truth' else '/localization/odometry',self.receive_pose,10)
        self.cost_sub = self.create_subscription(CostMaps,'/map_server/local_cost_maps',self.receive_cost,10)
        self.ready_pub = self.create_publisher(Bool,'/sim/navigation_ready',10)
        self.status_pub = self.create_publisher(String,'/sim/integration_status',10)
        self.execution_pub = self.create_publisher(NavigationExecutionStatus,
            '/navigation/execution_status',10)
        self.timer = self.create_timer(.1,self.update)

    def receive(self,key,message):
        try:
            self.state[key] = json.loads(message.data); self.received[key] = self.get_clock().now()
        except (ValueError,TypeError):
            self.state[key] = {}

    def receive_pose(self,message):
        self.pose = rclpy.time.Time.from_msg(message.header.stamp)

    def receive_cost(self,message):
        if message.maps:
            self.cost_stamp = rclpy.time.Time.from_msg(message.maps[0].header.stamp)

    def fresh(self,stamp,limit):
        return stamp is not None and -.01 <= (self.get_clock().now()-stamp).nanoseconds/1e9 <= limit

    def update(self):
        reasons = []
        semantic = self.state.get('perception',{}).get('semantic_ready',False)
        if not semantic: reasons.append('semantic_map_missing')
        pose = self.fresh(self.pose,self.pose_timeout)
        tf = bool(self.buffer.can_transform('map','chassis_link',rclpy.time.Time()))
        localization = self.state.get('localization', {})
        continuous = self.mode=='truth' or (self.fresh(self.received.get('localization'), self.pose_timeout)
                                           and localization.get('ready', False))
        if not pose or not tf or not continuous: reasons.append('localization_unavailable')
        registration = self.state.get('registration',{})
        global_fix = self.mode=='truth' or (self.fresh(self.received.get('registration'),1.)
            and registration.get('registered',False) and registration.get('source_fresh',False)
            and registration.get('current_source_valid', False)
            and 0 <= registration.get('fix_age_s',-1.) <= self.fix_timeout)
        if not global_fix: reasons.append('global_registration_unavailable')
        perception = self.fresh(self.cost_stamp,self.perception_timeout)
        if not perception: reasons.append('perception_unavailable')
        robot = self.state.get('robot',{})
        feedback = self.fresh(self.received.get('robot'),self.feedback_timeout)
        feedback = feedback and robot.get('joint_feedback_age_s') is not None and robot.get('odometry_feedback_age_s') is not None
        if feedback:
            feedback = all(-.01 <= robot[field] <= self.feedback_timeout for field in ('joint_feedback_age_s','odometry_feedback_age_s'))
        if not feedback: reasons.append('robot_feedback_unavailable')
        if robot.get('manual_motion_block_reason') in ('power_disabled','transform_timeout'):
            reasons.append(robot['manual_motion_block_reason'])
        if self.require_drive:
            drive = self.state.get('drive', {})
            if not self.fresh(self.received.get('drive'), self.feedback_timeout):
                reasons.append('drive_feedback_unavailable')
            elif not drive.get('ready', False):
                reasons.append('drive_'+drive.get('reason', 'unavailable'))
        ready = not reasons
        self.ready_pub.publish(Bool(data=ready))
        control = self.state.get('control', {})
        control_fresh = self.fresh(self.received.get('control'), .5)
        automatic = control_fresh and control.get('mode') == 'auto'
        permitted = ready and automatic and control.get('navigation_ready', False)
        execution = NavigationExecutionStatus()
        execution.header.stamp = self.get_clock().now().to_msg()
        execution.header.frame_id = 'chassis_link'
        execution.automatic = bool(automatic)
        execution.permitted = bool(permitted)
        execution.reason = (','.join(reasons) if reasons else 'control_status_stale' if not control_fresh
                            else control.get('mode_reason', 'manual') if not automatic
                            else 'permitted' if permitted else 'control_not_ready')
        self.execution_pub.publish(execution)
        self.status_pub.publish(String(data=json.dumps({'navigation_ready':ready,'reasons':reasons,
            'localization_mode':self.mode,'pose_ready':pose and tf and continuous,'global_registration_ready':global_fix,
            'perception_ready':perception,'semantic_map_ready':semantic,'robot_feedback_ready':feedback})))


def main():
    rclpy.init();node=IntegrationSupervisor()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
