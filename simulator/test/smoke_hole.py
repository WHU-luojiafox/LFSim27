#!/usr/bin/env python3
"""Run against a fresh default hole_demo.launch.py; sends the navigation goal."""
import time
import rclpy
from interfaces.msg import NavGoal, NavStatus, JointState
from nav_msgs.msg import Odometry

rclpy.init(); node=rclpy.create_node('hole_demo_smoke')
data={}; states=set(); shapes=set()
node.create_subscription(Odometry,'/sim/odom',lambda m:data.update(odom=m),10)
node.create_subscription(NavStatus,'/serial_bridge/chassis_status',lambda m:states.add(m.transform_state),10)
node.create_subscription(JointState,'/serial_bridge/joint_state',lambda m:(shapes.add(m.transformed),data.update(joint=m)),10)
pub=node.create_publisher(NavGoal,'/decision/nav_goal',10)
start=time.monotonic(); sent=False; last=-5
try:
    while time.monotonic()-start < 90:
        rclpy.spin_once(node,timeout_sec=.05); elapsed=time.monotonic()-start
        if elapsed>5 and not sent:
            pub.publish(NavGoal(x=5.,y=2.,fixed=True)); sent=True
        if 'odom' not in data or 'joint' not in data:continue
        p=data['odom'].pose.pose.position
        if elapsed-last>5:
            print(round(elapsed,1),round(p.x,3),round(p.y,3),'states',states,'shapes',shapes,flush=True);last=elapsed
        if p.x>4.5 and abs(p.y-2)<.25 and {3,5}.issubset(states) and 3 in shapes and data['joint'].transformed==4:
            print('PASS: autonomous traversal and physical restore',flush=True);break
    else:raise AssertionError('Goal/traversal handshake not reached')
finally:
    node.destroy_node();rclpy.shutdown()
