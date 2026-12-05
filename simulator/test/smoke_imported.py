#!/usr/bin/env python3
"""Verify imported motion, feedback and configured poses through native RobotBase."""
import argparse
import json
import math
import time
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import TwistStamped
from interfaces.msg import JointState, NavStatus, RoboCmd, ShootCmd
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState as RawJointState
from sensor_msgs.msg import Imu, PointCloud2
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from description.model import load_config


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expect-missing-feedback',action='store_true')
    parser.add_argument('--output')
    args=parser.parse_args()
    config=load_config(Path(get_package_share_directory('description'))/'config/desktop_robot.yaml')
    source=ET.parse(config['_urdf_file']).getroot()
    source_joints={joint.get('name') for joint in source.findall('joint')}
    movable_joints={joint.get('name') for joint in source.findall('joint') if joint.get('type')!='fixed'}
    four_axes=config['type']=='urdf_four_axis'
    roles=config['roles']
    folding=all(config['calibration'].get(key) is not None for key in ('fold_down','fold_up'))
    lidar_enabled=config.get('sensors',{}).get('lidar',{}).get('enabled',False)
    imu_enabled=config.get('sensors',{}).get('lidar_imu',{}).get('enabled',False)
    tip=source.find("joint[@name='"+roles['pitch']['joint']+"']/child").get('link')
    rclpy.init()
    node=rclpy.create_node('smoke_imported',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    data={}; velocities=[]; states=[]; transform_samples=[]
    def model_status(msg):
        model=json.loads(msg.data);data['model']=model
        if model.get('folding_enabled') and model.get('transform_state') in (3,5):
            transform_samples.append({'reason':model['manual_motion_block_reason'],
                                      'ready':model['manual_motion_ready'],
                                      'state':model['transform_state'],
                                      'velocity':data.get('velocity'),
                                      'raw':data.get('raw',{}).copy()})
    buffer=Buffer(); listener=TransformListener(buffer,node)
    subscriptions=[
        node.create_subscription(String,'/sim/model_status',model_status,10),
        node.create_subscription(RawJointState,'/joint_states',lambda msg:data.update(raw=dict(zip(msg.name,msg.position))),10),
        node.create_subscription(JointState,'/serial_bridge/joint_state',lambda msg:data.update(joint=msg),10),
        node.create_subscription(NavStatus,'/serial_bridge/chassis_status',lambda msg:(data.update(status=msg),states.append(msg.transform_state)),10)]
    if lidar_enabled:
        subscriptions.append(node.create_subscription(PointCloud2,'/sim/points',
            lambda msg:data.update(cloud=msg),qos_profile_sensor_data))
    if imu_enabled:
        subscriptions.append(node.create_subscription(Imu,'/sim/imu',
            lambda msg:data.update(imu=msg),qos_profile_sensor_data))
    def odometry(msg):
        velocity=(msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.angular.z)
        data.update(odom=msg,velocity=velocity);velocities.append((node.get_clock().now().nanoseconds,velocity))
    subscriptions.append(node.create_subscription(Odometry,'/sim/odom',odometry,10))
    command=node.create_publisher(TwistStamped,'/sim/manual_cmd_vel',10)
    nav_command=node.create_publisher(TwistStamped,'/nav_executor_omni/cmd_vel',10)
    power=node.create_publisher(Bool,'/sim/enable_power',10)
    mode=node.create_publisher(RoboCmd,'/nav_executor_omni/chassis_cmd',10)
    aim=node.create_publisher(ShootCmd,'/autoaim_controller/shoot_cmd',10)
    result={'missing_feedback_test':args.expect_missing_feedback,'velocities':{}}

    def wait(seconds,condition=None,send=None):
        start=node.get_clock().now().nanoseconds;deadline=time.monotonic()+max(20.,seconds*10)
        last_send=0.
        while time.monotonic()<deadline:
            now=time.monotonic()
            if send and now-last_send>=.02:send();last_send=now
            rclpy.spin_once(node,timeout_sec=.003)
            if condition and condition():return
            if not condition and (node.get_clock().now().nanoseconds-start)/1e9>=seconds:return
        raise AssertionError('Timed out; latest state: '+str(data.get('model')))

    def send_velocity(target=(0.,0.,0.),frame='chassis_link',age=0.,publisher=command):
        msg=TwistStamped();msg.header.stamp=(node.get_clock().now()-rclpy.duration.Duration(seconds=age)).to_msg()
        msg.header.frame_id=frame;msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z=target;publisher.publish(msg)

    def mean_velocity():
        last=velocities[-1][0]
        samples=[v for stamp,v in velocities if stamp>=last-400000000]
        return [sum(v[i] for v in samples)/len(samples) for i in range(3)]

    try:
        wait(20,condition=lambda:all(k in data for k in ('model','raw','odom','status')))
        assert movable_joints <= set(data['raw']) <= source_joints
        assert data['model']['calibration']==config['calibration']
        assert data['model']['profile']==config['type']
        assert data['model']['yaw_shared'] is (not four_axes)
        assert data['model']['mechanism_axis_count']==len(roles)
        assert set(data['model']['hold_error_rad'])==set(roles)
        assert data['model']['feedback_timeout_s']==config['simulation']['feedback_timeout']
        assert data['model']['feedback_future_tolerance_s']==config['simulation'].get('feedback_future_tolerance',0.)
        assert data['model']['hold_tolerance_rad']==config['simulation']['hold_tolerance']
        assert data['model']['folding_enabled'] is folding
        assert data['model']['lidar_enabled'] is lidar_enabled
        assert data['model']['lidar_imu_enabled'] is imu_enabled
        for key in ('navigation_enabled','aiming_enabled','gimbal_imu_enabled'):
            assert data['model'][key] is False,(key,data['model'])
        if not folding:assert data['status'].transform_state==0
        if args.expect_missing_feedback:
            wait(2.,send=lambda:send_velocity((.2,0.,0.)))
            assert not data['model']['manual_motion_ready'] and not data['model']['pose_hold_captured']
            assert data['model']['manual_motion_block_reason']=='joint_feedback_missing'
            assert data['model']['joint_feedback_age_s'] is None
            assert 'joint' not in data
            assert max(map(abs,mean_velocity()))<.02,mean_velocity()
            result['motion_blocked_without_encoder']=True
        else:
            wait(20,condition=lambda:data['model']['manual_motion_ready'] and 'joint' in data)
            wait(3.,condition=lambda:buffer.can_transform('map',tip,rclpy.time.Time())
                 and buffer.can_transform('chassis_link','base_link',rclpy.time.Time()))
            for role,frame in config.get('frame_aliases',{}).items():
                child=source.find("joint[@name='"+roles[role]['joint']+"']/child").get('link')
                wait(3.,condition=lambda:buffer.can_transform(child,frame,rclpy.time.Time()))
                transform=buffer.lookup_transform(child,frame,rclpy.time.Time()).transform
                assert max(abs(v) for v in (transform.translation.x,transform.translation.y,transform.translation.z,
                                           transform.rotation.x,transform.rotation.y,transform.rotation.z))<1e-8
                assert abs(transform.rotation.w-1)<1e-8
            for frame,child in config.get('link_frame_aliases',{}).items():
                wait(3.,condition=lambda:buffer.can_transform(child,frame,rclpy.time.Time()))
                transform=buffer.lookup_transform(child,frame,rclpy.time.Time()).transform
                assert max(abs(v) for v in (transform.translation.x,transform.translation.y,transform.translation.z,
                                           transform.rotation.x,transform.rotation.y,transform.rotation.z))<1e-8
                assert abs(transform.rotation.w-1)<1e-8
            assert data['model']['manual_motion_block_reason']=='ready'
            raw=data['raw'];joint=data['joint']
            for field,role in [('big_yaw_angle','big_yaw' if four_axes else 'yaw'),
                               ('roll_angle','fold'),('yaw_angle','yaw'),('pitch_angle','pitch')]:
                spec=roles[role]
                assert abs(getattr(joint,field)-spec['feedback_sign']*raw[spec['joint']])<.005
            assert joint.transformed==(4 if folding else 0)
            assert data['odom'].child_frame_id=='chassis_link'
            buffer.lookup_transform('map',tip,rclpy.time.Time())
            buffer.lookup_transform('chassis_link','base_link',rclpy.time.Time())
            if 'lidar_link' in config.get('link_frame_aliases',{}):
                wait(3.,condition=lambda:buffer.can_transform('map','lidar_link',rclpy.time.Time()))
            else:
                assert not buffer.can_transform('map','lidar_link',rclpy.time.Time())
            assert not buffer.can_transform('map','imu_world',rclpy.time.Time())
            if imu_enabled:
                wait(3.,condition=lambda:'imu' in data and buffer.can_transform('map',
                     data['imu'].header.frame_id,rclpy.time.Time.from_msg(data['imu'].header.stamp)))
                imu=data['imu']
                assert imu.header.frame_id==config['sensors']['lidar_imu']['frame']
                acceleration=[getattr(imu.linear_acceleration,k) for k in ('x','y','z')]
                assert abs(math.sqrt(sum(v*v for v in acceleration))-9.8)<.3,acceleration
            if lidar_enabled:
                wait(3.,condition=lambda:'cloud' in data and buffer.can_transform('map',
                     data['cloud'].header.frame_id,rclpy.time.Time.from_msg(data['cloud'].header.stamp)))
                cloud=data['cloud'];lidar=config['sensors']['lidar']
                assert cloud.header.frame_id==lidar['frame']
                assert cloud.width*cloud.height==lidar['samples']*lidar['vertical_samples']
                assert {'x','y','z'} <= {field.name for field in cloud.fields}
            for name,target in [('forward',(.2,0.,0.)),('lateral',(0.,.2,0.)),('rotation',(0.,0.,.3))]:
                wait(2.5,send=lambda:send_velocity(target))
                actual=mean_velocity();result['velocities'][name]=actual
                assert max(abs(a-b) for a,b in zip(actual,target))<.04,(name,actual)
                print(name,actual,flush=True)
                wait(1.5,send=send_velocity)
            wait(2.)
            assert max(map(abs,mean_velocity()))<.02
            for frame,age,target in [('map',0.,(.2,0.,0.)),('chassis_link',2.,(.2,0.,0.)),('chassis_link',0.,(math.nan,0.,0.))]:
                wait(.7,send=lambda:send_velocity(target,frame,age))
                assert max(map(abs,mean_velocity()))<.02
            wait(.7,send=lambda:send_velocity((.2,0.,0.),publisher=nav_command))
            assert max(map(abs,mean_velocity()))<.02
            if folding:
                # Start folding while driving: joint trajectories must wait for measured chassis stop.
                wait(1.,send=lambda:send_velocity((.15,0.,0.)))
                for target,blocked,key in ((3,3,'fold_down'),(4,5,'fold_up')):
                    states.clear();transform_samples.clear()
                    send=lambda:(mode.publish(RoboCmd(mode=target)),send_velocity((.15,0.,0.)))
                    wait(10.,condition=lambda:blocked in states and data['model']['manual_motion_ready']
                         and data['joint'].transformed==target,send=send)
                    assert transform_samples and not any(sample['ready'] for sample in transform_samples)
                    moving=[sample for sample in transform_samples if sample['reason'] in ('folding','restoring')]
                    assert moving and all(max(map(abs,s['velocity']))<.035 for s in moving),moving[-1:]
                    actual={role:data['raw'][spec['joint']] for role,spec in roles.items()}
                    for role,value in config['calibration'][key].items():
                        assert abs(actual[role]-value)<=config['simulation']['hold_tolerance'],(key,role,actual)
                    result[key]={'raw_joint_rad':actual,'blocked_states':sorted(set(states)),
                                 'blocked_samples':len(transform_samples),
                                 'max_chassis_speed_during_joint_motion':max(max(map(abs,s['velocity'])) for s in moving)}
                    print(key,actual,flush=True)
                    wait(1.,send=lambda:send_velocity((.15,0.,0.)))
                    assert abs(mean_velocity()[0]-.15)<.04
                    wait(1.,send=send_velocity)
                result['fold_restore_all_axes_gate_verified']=True
            else:
                for target in (3,4):wait(.5,send=lambda:mode.publish(RoboCmd(mode=target)))
            held=data['raw'].copy()
            wait(.7,send=lambda:aim.publish(ShootCmd(yaw=.5,pitch=.3)))
            for joint_name in [role['joint'] for role in roles.values()]:
                assert abs(data['raw'][joint_name]-held[joint_name])<.01,(joint_name,held,data['raw'])
            assert data['joint'].transformed==(4 if folding else 0)
            assert data['status'].transform_state==(4 if folding else 0)
            wait(1.,send=lambda:(power.publish(Bool(data=False)),send_velocity((.2,0.,0.))))
            assert not data['model']['manual_motion_ready'] and max(map(abs,mean_velocity()))<.02
            assert data['model']['manual_motion_block_reason']=='power_disabled'
            wait(2.,condition=lambda:data['model']['manual_motion_ready'],send=lambda:power.publish(Bool(data=True)))
            assert node.count_publishers('/small_glim/registered_cloud')==0
            if lidar_enabled:
                age=(node.get_clock().now()-rclpy.time.Time.from_msg(data['cloud'].header.stamp)).nanoseconds/1e9
                assert 0<=age<1.,age
                result['lidar']={'frame':data['cloud'].header.frame_id,
                                 'points_per_scan':data['cloud'].width*data['cloud'].height,
                                 'latest_age_s':age}
            if imu_enabled:
                age=(node.get_clock().now()-rclpy.time.Time.from_msg(data['imu'].header.stamp)).nanoseconds/1e9
                assert 0<=age<.1,age
                result['lidar_imu']={'frame':data['imu'].header.frame_id,'latest_age_s':age}
            result.update(mapped_feedback_verified=True,tf_verified=True,unknown_aim_rejected=True,
                          invalid_and_timeout_stops=True,power_gate_verified=True,
                          lidar_enabled=lidar_enabled,gimbal_imu_absent=True)
        result.update(passed=True,model_status=data['model'])
        print(json.dumps(result,indent=2),flush=True)
        if args.output:
            Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
    finally:
        send_velocity();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
