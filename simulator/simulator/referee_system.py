"""Minimal native referee feedback for navigation; no competition adjudication."""
import rclpy
from rclpy.node import Node
from interfaces.msg import RobotStatus, CompStage

class RefereeSystem(Node):
    def __init__(self):
        super().__init__('referee_system')
        self.color=self.declare_parameter('robot_color',False).value
        self.hp=self.declare_parameter('hp',400).value
        self.ammo=self.declare_parameter('projectile_allowance',200).value
        self.stage=self.declare_parameter('game_progress',4).value
        self.remaining=self.declare_parameter('stage_remain_time',420).value
        self.status_pub=self.create_publisher(RobotStatus,'/serial_bridge/robot_status',10)
        self.stage_pub=self.create_publisher(CompStage,'/serial_bridge/comp_stage',10)
        self.create_timer(.1,self.update)
    def update(self):
        status=RobotStatus(robot_color=self.color,current_hp=self.hp,maximum_hp=self.hp,projectile_allowance_17mm=self.ammo)
        self.status_pub.publish(status)
        self.stage_pub.publish(CompStage(game_progress=self.stage,stage_remain_time=self.remaining))

def main():
    rclpy.init();node=RefereeSystem()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
