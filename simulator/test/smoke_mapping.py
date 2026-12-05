#!/usr/bin/env python3
"""Exercise real sensor mapping, asynchronous saving, alignment, and session restart."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from rclpy.qos import QoSProfile, DurabilityPolicy
from simulator.map_io import read_xyz_pcd


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('smoke_mapping', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    state = {}
    odom_count = [0]
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions = []
    for key, topic in [('native','/small_glim/mapping_status'),('session','/mapping/status'),
                       ('registration','/odom_localizer/status'),('localization','/localization/status')]:
        subscriptions.append(node.create_subscription(String,topic,lambda m,k=key:state.update({k:json.loads(m.data)}),10))
    subscriptions.append(node.create_subscription(PointCloud2,'/small_glim/global_map',lambda m:state.update(cloud=m),qos))
    subscriptions.append(node.create_subscription(RosPath,'/mapping/body_path',lambda m:state.update(path=m),qos))
    def odometry(message):
        state['odom'] = message
        odom_count[0] += 1
    subscriptions.append(node.create_subscription(Odometry,'/localization/odometry',odometry,10))
    subscriptions.append(node.create_subscription(Odometry,'/sim/odom',lambda m:state.update(truth=m),10))
    command = node.create_publisher(TwistStamped,'/sim/manual_cmd_vel',10)
    clients = {key:node.create_client(kind,topic) for key,kind,topic in [
        ('save',Trigger,'/mapping/save'),('finish',Trigger,'/mapping/finish'),('start',SetBool,'/small_glim/set_mapping')]}
    result = {}

    def send(vx=0.,vy=0.,omega=0.):
        msg=TwistStamped();msg.header.frame_id='chassis_link';msg.header.stamp=node.get_clock().now().to_msg()
        msg.twist.linear.x=vx;msg.twist.linear.y=vy;msg.twist.angular.z=omega;command.publish(msg)

    def wait(condition, timeout=120., velocity=None):
        deadline=time.monotonic()+timeout;last=0.
        while time.monotonic()<deadline:
            if velocity is not None and time.monotonic()-last>.03:
                send(*velocity);last=time.monotonic()
            rclpy.spin_once(node,timeout_sec=.005)
            if condition():return
        raise AssertionError('Timed out; latest state: '+json.dumps({k:v for k,v in state.items() if k not in ('cloud','path','odom')}))

    def move(seconds,velocity):
        started=node.get_clock().now().nanoseconds/1.e9
        wait(lambda:node.get_clock().now().nanoseconds/1.e9-started>=seconds,velocity=velocity)

    def call(key, request, velocity=(0.,0.,0.)):
        assert clients[key].wait_for_service(timeout_sec=5.),key+' service missing'
        future=clients[key].call_async(request);wait(future.done,timeout=45.,velocity=velocity)
        response=future.result();assert response.success,(key,response.message)
        return response.message

    def check_export(message):
        files=json.loads(message);raw=Path(files['raw_pcd']);aligned=Path(files['aligned_pcd'])
        meta=json.loads(Path(str(aligned)+'.json').read_text())
        source=read_xyz_pcd(raw);target=read_xyz_pcd(aligned);T=np.array(meta['T_target_source'])
        np.testing.assert_allclose(target,source@T[:3,:3].T+T[:3,3],atol=3.e-6)
        assert len(source)==meta['points'] and meta['source_frame']=='slam_odom' and meta['frame_id']=='map'
        assert hashlib.sha256(aligned.read_bytes()).hexdigest()==meta['sha256']
        assert raw.parent.parent.joinpath('mapping.pcd').is_file()
        return {'raw':str(raw),'aligned':str(aligned),'points':len(source),'sha256':meta['sha256']}

    try:
        wait(lambda:state.get('native',{}).get('keyframes',0)>0 and state.get('registration',{}).get('registered')
             and state.get('cloud') is not None and state['cloud'].width > 0
             and state.get('odom') is not None and state.get('truth') is not None)
        assert state['cloud'].header.frame_id=='slam_odom'
        assert node.count_publishers('/sim/points')==1 and node.count_publishers('/small_glim/odometry')==1
        initial=state['native']['output_directory'];result['initial_output_directory']=initial
        result['initial_points']=state['cloud'].width
        p=state['truth'].pose.pose.position;initial_position=np.array([p.x,p.y])
        # A save while moving must preserve live odometry and the native command path.
        count=odom_count[0];move(3.,(.12,0.,0.))
        result['moving_save']=check_export(call('save',Trigger.Request(),(.12,0.,0.)))
        move(3.,(0.,.10,0.));move(2.,(0.,0.,.18));move(4.,(0.,0.,0.))
        p=state['truth'].pose.pose.position
        result['actual_body_displacement_m']=float(np.linalg.norm(np.array([p.x,p.y])-initial_position))
        assert result['actual_body_displacement_m']>.20,'Robot did not actually move'
        assert odom_count[0]-count>40,'Odometry stopped during mapping IO'
        wait(lambda:state['native'].get('save_count',0)>=2)
        result['autosave_count']=state['native']['save_count']
        assert state['path'].header.frame_id=='slam_odom' and len(state['path'].poses)>5
        result['trajectory_poses']=len(state['path'].poses)
        result['first_finish']=check_export(call('finish',Trigger.Request()))
        wait(lambda:state['native'].get('finished'))
        final_hash=hashlib.sha256(Path(result['first_finish']['raw']).read_bytes()).hexdigest()
        move(1.,(0.,0.,0.))
        assert state.get('localization',{}).get('ready'),'Finishing mapping stopped localization'
        restarted=call('start',SetBool.Request(data=True))
        assert restarted!=initial,'Restart overwrote the old session'
        wait(lambda:state['native'].get('output_directory')==restarted and state['native'].get('keyframes',0)>0)
        result['restart_output_directory']=restarted
        result['restart_finish']=check_export(call('finish',Trigger.Request()))
        assert hashlib.sha256(Path(result['first_finish']['raw']).read_bytes()).hexdigest()==final_hash
        # A late subscriber must receive the final full map via transient-local QoS.
        late=[]
        subscription=node.create_subscription(PointCloud2,'/small_glim/global_map',late.append,qos)
        wait(lambda:any(message.width>0 for message in late));assert late[-1].width>0
        node.destroy_subscription(subscription)
        result['late_subscriber_points']=late[-1].width
        result['odom_messages_during_motion_and_saves']=odom_count[0]-count
        result['success']=True
    finally:
        send()
        Path(args.output).write_text(json.dumps(result,indent=2))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
