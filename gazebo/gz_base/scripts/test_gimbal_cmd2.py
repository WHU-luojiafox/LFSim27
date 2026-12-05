#!/usr/bin/env python3
"""Publish native sentry test commands for 5 seconds; run only in simulation."""
import argparse
import time
import rclpy
from geometry_msgs.msg import TwistStamped
from interfaces.msg import ShootCmd

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--x',type=float,default=0.)
    parser.add_argument('--y',type=float,default=0.)
    parser.add_argument('--yaw',type=float,default=0.)
    parser.add_argument('--pitch',type=float,default=0.)
    parser.add_argument('--shoot-mode',type=int,choices=[0,1,2],default=0)
    args=parser.parse_args();rclpy.init()
    node=rclpy.create_node('test_gimbal_cmd2',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    chassis=False
    pub=node.create_publisher(TwistStamped if chassis else ShootCmd,
        '/nav_executor_omni/cmd_vel' if chassis else '/autoaim_controller/shoot_cmd',10)
    end=time.monotonic()+5
    try:
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if chassis:
                msg=TwistStamped();msg.header.stamp=node.get_clock().now().to_msg();msg.header.frame_id='chassis_link'
                msg.twist.linear.x=args.x;msg.twist.linear.y=args.y;msg.twist.angular.z=args.yaw
            else:msg=ShootCmd(yaw=args.yaw,pitch=args.pitch,shoot_mode=args.shoot_mode)
            pub.publish(msg)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
