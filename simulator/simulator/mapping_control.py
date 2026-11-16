"""Save or finish a mapping session and wait for the actual disk result."""
import argparse
import json
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_srvs.srv import Trigger
from geometry_msgs.msg import TwistStamped
from description.model import load_config
from description.imported import resolve_resource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['save', 'finish'])
    parser.add_argument('--timeout', type=float)
    args = parser.parse_args()
    config = yaml.safe_load((Path(get_package_share_directory('simulator'))/'config/autonomy.yaml').read_text())
    timeout = args.timeout or config['mapping']['shutdown_timeout']
    body_frame = load_config(resolve_resource(config['model_config']))['base_frame']
    rclpy.init()
    node = rclpy.create_node('mapping_control', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    client = node.create_client(Trigger, '/mapping/' + args.action)
    stop = node.create_publisher(TwistStamped, '/sim/manual_cmd_vel', 10)
    success = False
    try:
        if not client.wait_for_service(timeout_sec=3.):
            raise RuntimeError('Mapping service is unavailable')
        deadline = time.monotonic() + timeout
        def send_stop():
            message = TwistStamped()
            message.header.frame_id = body_frame
            message.header.stamp = node.get_clock().now().to_msg()
            stop.publish(message)
        if args.action == 'finish':
            started = None
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
                now = node.get_clock().now().nanoseconds / 1.e9
                if now > 0:
                    send_stop()
                    if started is None: started = now
                    if now-started >= config['mapping']['finish_drain_seconds']: break
            else:
                raise TimeoutError('Simulation clock did not advance enough to drain LIO; raw checkpoints remain available')
        future = client.call_async(Trigger.Request())
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if args.action == 'finish': send_stop()
        if not future.done():
            raise TimeoutError('Map operation timed out; inspect mapping status before closing')
        result = future.result()
        success = result.success
        print(json.dumps({'success': success, 'result': result.message}), flush=True)
    except Exception as error:
        print(json.dumps({'success': False, 'error': str(error)}), flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if success else 1)
