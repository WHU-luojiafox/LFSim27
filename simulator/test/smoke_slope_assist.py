#!/usr/bin/env python3
"""Physical ramp regression using the imported robot and native C++ control.

Runs an isolated Gazebo server with a continuous 20 degree up/plateau/down
surface, no GPU lidar. IMU, wheel contacts and native actuator path remain real.
The readiness heartbeat below is a fixture input, not a localization test.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped, QuaternionStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


def fixture(directory):
    height=2*math.tan(math.radians(20))
    profile=[(-4.,0.),(2.,0.),(4.,height),(6.,height),(8.,0.),(14.,0.)]
    triangles=[]
    for (x1,z1),(x2,z2) in zip(profile,profile[1:]):
        a,b,c,d=[(x1,-4,z1),(x2,-4,z2),(x2,4,z2),(x1,4,z1)]
        triangles.extend([(a,b,c),(a,c,d)])
        for side in (-4.,4.):
            a,b,c,d=(x1,side,-.3),(x2,side,-.3),(x2,side,z2),(x1,side,z1)
            triangles.extend([(a,b,c),(a,c,d)])
    # Static terrain collision only needs the top and sides; a backing plane is unnecessary.
    stl=['solid slope_fixture']
    for triangle in triangles:
        a,b,c=map(np.asarray,triangle);n=np.cross(b-a,c-a);n=n/np.linalg.norm(n)
        stl.extend(['facet normal '+' '.join(map(str,n)),'outer loop'])
        stl.extend('vertex '+' '.join(map(str,v)) for v in triangle)
        stl.extend(['endloop','endfacet'])
    stl.append('endsolid slope_fixture');mesh=directory/'ramp.stl';mesh.write_text('\n'.join(stl))
    root=ET.Element('sdf',version='1.7');world=ET.SubElement(root,'world',name='slope_test')
    physics=ET.SubElement(world,'physics',name='physics',type='ignored')
    ET.SubElement(physics,'max_step_size').text='.001';ET.SubElement(physics,'real_time_factor').text='1.0'
    for filename,name in [('physics','Physics'),('user-commands','UserCommands'),('imu','Imu')]:
        ET.SubElement(world,'plugin',filename='ignition-gazebo-'+filename+'-system',name='ignition::gazebo::systems::'+name)
    terrain=ET.SubElement(world,'model',name='terrain');ET.SubElement(terrain,'static').text='true';link=ET.SubElement(terrain,'link',name='terrain')
    col=ET.SubElement(link,'collision',name='collision');geom=ET.SubElement(col,'geometry');m=ET.SubElement(geom,'mesh');ET.SubElement(m,'uri').text=str(mesh)
    wall=ET.SubElement(world,'model',name='blocker');ET.SubElement(wall,'static').text='true';ET.SubElement(wall,'pose').text='10.1 0 .5 0 0 0'
    col=ET.SubElement(ET.SubElement(wall,'link',name='wall'),'collision',name='collision');box=ET.SubElement(ET.SubElement(col,'geometry'),'box');ET.SubElement(box,'size').text='.2 8 1'
    ET.indent(root);path=directory/'world.sdf';ET.ElementTree(root).write(path)
    return path


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--baseline',action='store_true');args=parser.parse_args()
    directory=args.output.resolve();directory.mkdir(parents=True,exist_ok=True)
    os.environ['ROS_DOMAIN_ID']='196';os.environ['ROS_LOCALHOST_ONLY']='1'
    os.environ['IGN_PARTITION']='slope_regression_'+uuid.uuid4().hex
    model=yaml.safe_load((Path(get_package_share_directory('description'))/'config/desktop_robot.yaml').read_text())
    model['sensors']['lidar']['enabled']=False
    model_path=directory/'model.yaml';model_path.write_text(yaml.safe_dump(model))
    drive=yaml.safe_load((Path(get_package_share_directory('simulator'))/'config/omni_drive.yaml').read_text())
    drive['slope_assist']['enabled']=not args.baseline
    drive_path=directory/'drive.yaml';drive_path.write_text(yaml.safe_dump(drive))
    scene=directory/'scene.yaml';scene.write_text(yaml.safe_dump({'world':'slope_test','robots':{'slope_test':[{'name':model['name'],'color':'blue','x_pose':.5,'y_pose':0.,'z_pose':.2,'yaw':0.}]}}))
    world=fixture(directory)
    command=['ros2','launch','simulator','bringup_sim.launch.py','headless:=true','start_referee:=false',
        'integrated_control:=true','gz_world_path:='+str(scene),'world:='+str(world),
        'model_config:='+str(model_path),'drive_config:='+str(drive_path)]
    log=(directory/'simulation.log').open('w');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('slope_fixture_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
    state={};trace=[];subscriptions=[]
    for key,topic in [('drive','/sim/drive_status'),('model','/sim/model_status')]:
        subscriptions.append(node.create_subscription(String,topic,lambda m,k=key:state.update({k:json.loads(m.data)}),10))
    subscriptions.append(node.create_subscription(Odometry,'/sim/odom',lambda m:state.update(odom=m),10))
    subscriptions.append(node.create_subscription(JointState,'/joint_states',lambda m:state.update(joints=dict(zip(m.name,m.position))),10))
    manual=node.create_publisher(TwistStamped,'/sim/manual_cmd_vel',10)
    auto=node.create_publisher(TwistStamped,'/nav_executor_omni/cmd_vel',10)
    mode=node.create_publisher(String,'/sim/control_mode',10)
    readiness=node.create_publisher(Bool,'/sim/navigation_ready',10)
    heading=node.create_publisher(QuaternionStamped,'/nav_executor_omni/hole_heading',10)
    power=node.create_publisher(Bool,'/sim/enable_power',10)
    phase='initializing';last_trace=-1.;result={}
    def now():return node.get_clock().now().nanoseconds/1.e9
    def x():return state['odom'].pose.pose.position.x
    def send(v=0.,publisher=manual):
        if not rclpy.ok():return
        m=TwistStamped();m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id='chassis_link';m.twist.linear.x=v;publisher.publish(m)
    def wait(seconds=None,condition=None,send_action=None,timeout=45.):
        nonlocal last_trace
        start=now();deadline=time.monotonic()+max(30.,timeout*4);last_send=0.
        while time.monotonic()<deadline:
            if process.poll() is not None:raise RuntimeError('Simulator exited')
            if time.monotonic()-last_send>.025:
                readiness.publish(Bool(data=True))
                if send_action:send_action()
                last_send=time.monotonic()
            rclpy.spin_once(node,timeout_sec=.005)
            if 'odom' in state and 'drive' in state and now()-last_trace>.1:
                o=state['odom'];trace.append(dict(sim_s=now(),phase=phase,x=x(),y=o.pose.pose.position.y,z=o.pose.pose.position.z,
                    speed=math.hypot(o.twist.twist.linear.x,o.twist.twist.linear.y),drive=state['drive']))
                last_trace=now();(directory/'progress.json').write_text(json.dumps(trace[-1],indent=2))
            if condition and condition():return
            if seconds is not None and now()-start>=seconds:return
            if now()-start>timeout:break
        raise AssertionError('Timed out in '+phase+': '+str(state.get('drive')))
    def snapshot():return dict(x=x(),drive=state['drive'])
    try:
        wait(condition=lambda:state.get('model',{}).get('manual_motion_ready') and state.get('drive',{}).get('ready') and 'odom' in state,timeout=30.)
        if args.baseline:
            phase='baseline_uphill';wait(25.,send_action=lambda:send(.2),timeout=30.)
            result['baseline']=snapshot();send();wait(1.,send_action=send)
        else:
            phase='flat';wait(condition=lambda:x()>1.25,send_action=lambda:send(.2),timeout=12.)
            result['flat']=snapshot();assert not state['drive']['slope_active']
            phase='big_yaw_mount_correction';mode.publish(String(data='auto'))
            def rotate_sensor():
                send(publisher=auto);m=QuaternionStamped();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg();m.quaternion.z=math.sin(.7/2);m.quaternion.w=math.cos(.7/2);heading.publish(m)
            wait(3.,send_action=rotate_sensor)
            result['big_yaw']=dict(angle=state['joints']['gimbal_big_yaw'],**snapshot())
            assert abs(result['big_yaw']['angle']-.7)<.1,result['big_yaw']
            assert not state['drive']['slope_active'] and state['drive']['tilt_deg']<3.
            send();wait(2.,send_action=send)
            phase='uphill';wait(condition=lambda:x()>3.,send_action=lambda:send(.2),timeout=30.)
            result['uphill']=snapshot();assert state['drive']['slope_active']
            phase='uphill_hold';wait(3.,send_action=send);result['uphill_hold']=snapshot()
            recent=[t for t in trace if t['phase']==phase and t['sim_s']>now()-1.]
            assert max(t['speed'] for t in recent)<.04,recent[-1]
            assert abs(x()-result['uphill']['x'])<.12
            phase='crest';wait(condition=lambda:x()>4.6,send_action=lambda:send(.2),timeout=25.)
            wait(2.,send_action=send);result['crest']=snapshot()
            phase='downhill';wait(condition=lambda:x()>7.,send_action=lambda:send(.2),timeout=25.)
            result['downhill']=snapshot();assert state['drive']['slope_active']
            phase='downhill_hold';wait(3.,send_action=send);result['downhill_hold']=snapshot()
            recent=[t for t in trace if t['phase']==phase and t['sim_s']>now()-1.]
            assert max(t['speed'] for t in recent)<.04,recent[-1]
            assert abs(x()-result['downhill']['x'])<.12
            phase='exit';wait(condition=lambda:x()>8.7,send_action=lambda:send(.2),timeout=20.)
            wait(2.,send_action=send);result['exit']=snapshot();assert not state['drive']['slope_active']
            phase='blocked';wait(condition=lambda:state['drive']['traction_blocked'],send_action=lambda:send(.2),timeout=20.)
            result['blocked']=snapshot();wait(.5,send_action=lambda:send(.2));assert state['drive']['traction_blocked']
            phase='clear_protection';wait(2.,send_action=send);assert state['drive']['ready'];result['cleared']=snapshot()
            phase='power_off';power.publish(Bool(data=False));wait(1.);result['power_off']=snapshot()
            assert state['drive']['reason']=='power_disabled'
            assert np.linalg.norm(state['drive']['applied_force_xy'])==0.
            assert np.linalg.norm(state['drive']['gravity_force_xy'])==0.
            power.publish(Bool(data=True));wait(2.,send_action=send)
            result['max_actual_speed_mps']=max(t['speed'] for t in trace if t['phase'] in ('flat','uphill','downhill'))
            result['max_applied_force_N']=max(np.linalg.norm(t['drive']['applied_force_xy']) for t in trace)
            assert result['max_applied_force_N']<=150.001
            for sample in trace:
                drive=sample['drive']
                if not drive.get('propulsion_allowed',True):
                    assert np.linalg.norm(drive['applied_force_xy'])==0.
                    assert np.linalg.norm(drive['target_velocity'])==0.
            result['support_transient_samples']=sum(t['drive']['reason']=='support_transient' for t in trace)
        result['success']=True
    except Exception as error:
        result.update(success=False,error=str(error),failed_phase=phase,last=snapshot() if 'odom' in state else state)
        raise
    finally:
        try:
            send();(directory/'result.json').write_text(json.dumps(result,indent=2));(directory/'trace.json').write_text(json.dumps(trace))
            print(json.dumps(result,indent=2),flush=True)
        finally:
            if process.poll() is None:process.send_signal(signal.SIGINT)
            try:process.wait(timeout=15)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=10)
            log.close();node.destroy_node()
            if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
