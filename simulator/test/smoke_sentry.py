#!/usr/bin/env python3
"""Run against sim.launch.py (empty world, navigation stopped). Moves the test robot."""
import math
import time
import rclpy
from geometry_msgs.msg import TwistStamped
from interfaces.msg import RoboCmd, JointState, NavStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2


def main():
    rclpy.init()
    node = rclpy.create_node('sentry_smoke', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    data = {}; states = []
    node.create_subscription(JointState, '/serial_bridge/joint_state', lambda m: data.update(j=m), 10)
    node.create_subscription(NavStatus, '/serial_bridge/chassis_status', lambda m: (data.update(s=m), states.append(m.transform_state)), 10)
    node.create_subscription(Odometry, '/sim/odom', lambda m: data.update(o=m), 10)
    node.create_subscription(PointCloud2, '/small_glim/registered_cloud', lambda m: data.update(cloud=m), 10)
    mode = node.create_publisher(RoboCmd, '/nav_executor_omni/chassis_cmd', 10)
    cmd = node.create_publisher(TwistStamped, '/nav_executor_omni/cmd_vel', 10)

    def wait(seconds, send=None, condition=None):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            if send: send()
            rclpy.spin_once(node, timeout_sec=.02)
            if condition and condition(): return
        if condition: raise AssertionError('Timed out waiting for measured feedback')

    def command(vx=0., vy=0., omega=0., frame='chassis_link', age=0.):
        msg = TwistStamped(); msg.header.stamp = (node.get_clock().now()-rclpy.duration.Duration(seconds=age)).to_msg()
        msg.header.frame_id = frame; msg.twist.linear.x = vx; msg.twist.linear.y = vy; msg.twist.angular.z = omega
        cmd.publish(msg)

    def velocity():
        v = data['o'].twist.twist
        return (v.linear.x,v.linear.y,v.angular.z)

    try:
        wait(15, condition=lambda: all(k in data for k in ('j','s','o','cloud')) and data['s'].transform_state == 4)
        assert data['o'].header.frame_id == 'odom'
        assert data['cloud'].header.frame_id == 'lidar_link' and data['cloud'].width > 0
        for target, blocked in ((3,3),(4,5)):
            states.clear()
            wait(15, send=lambda: mode.publish(RoboCmd(mode=target)), condition=lambda: blocked in states and data['s'].transform_state == 4 and data['j'].transformed == target)
            print('transform',target,'BLOCKED -> READY; roll',data['j'].roll_angle,flush=True)
        for target in ((.3,0.,0.),(0.,.3,0.),(0.,0.,.4)):
            wait(3, send=lambda: command(*target))
            measured=velocity(); print('target',target,'measured',measured,flush=True)
            assert all(abs(a-b)<.08 for a,b in zip(target,measured))
        wait(2); assert sum(map(abs,velocity())) < .05
        for kwargs in ({'frame':'map'},{'age':2.},{'vx':math.nan}):
            wait(1,send=lambda:command(**({'vx':.3}|kwargs)))
            assert sum(map(abs,velocity())) < .05
        print('PASS: measured transform, xyz commands, timeout, invalid frame/stamp/NaN, point cloud',flush=True)
    finally:
        command(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
