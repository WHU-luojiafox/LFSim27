#!/usr/bin/env python3
"""Check actual DART anisotropic contact using the imported wheel collision.

Two unpowered wheels are constrained against rotation by two prismatic guides.
The guides permit downhill and surface-normal translation, so the contact still
carries the weight. On a 0.1 rad slope, axle-direction sliding should occur while
rolling-direction sliding should be held by static friction. OmniDrive is absent.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from description.model import element, load_config, render


def messages(path):
    content = path.read_text()
    decoder = json.JSONDecoder()
    position = 0
    while position < len(content):
        while position < len(content) and content[position].isspace():
            position += 1
        if position == len(content):
            return
        value, position = decoder.raw_decode(content, position)
        yield value


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--model-config', type=Path, default=Path(
        get_package_share_directory('description'))/'config/desktop_robot.yaml')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    config = load_config(args.model_config)
    source = ET.fromstring(render(config)).find('model')
    joint = source.find("joint[@name='"+config['wheels'][0]['joint']+"']")
    wheel_link = source.find("link[@name='"+joint.findtext('child')+"']")
    radius = float(wheel_link.findtext('./collision/geometry/cylinder/radius'))
    root = ET.Element('sdf', version='1.8')
    world = element(root, 'world', name='friction_probe')
    physics = element(world, 'physics', name='physics', type='ignored')
    element(physics, 'max_step_size', .001)
    element(physics, 'real_time_factor', 1)
    element(world, 'plugin', filename='ignition-gazebo-physics-system',
            name='ignition::gazebo::systems::Physics')
    floor = element(world, 'model', name='slope')
    element(floor, 'static', 'true')
    element(floor, 'pose', '0 0 0 0 0.1 0')
    floor_collision = element(element(floor, 'link', name='ground'), 'collision', name='ground')
    plane = element(element(floor_collision, 'geometry'), 'plane')
    element(plane, 'normal', '0 0 1')
    element(plane, 'size', '100 100')
    for name, y, yaw in [('lateral', -1, 0), ('rolling', 1, math.pi/2)]:
        model = element(world, 'model', name=name)
        element(model, 'pose', f'0 {y} 0 0 0.1 0')
        guide = element(model, 'link', name='guide')
        element(guide, 'pose', f'0 0 {radius+.002} 0 0 0')
        inertial = element(guide, 'inertial')
        element(inertial, 'mass', .001)
        tensor = element(inertial, 'inertia')
        for key, value in dict(ixx=.001, iyy=.001, izz=.001, ixy=0, ixz=0, iyz=0).items():
            element(tensor, key, value)
        wheel = element(model, 'link', name='wheel')
        element(wheel, 'pose', f'0 0 {radius+.002} 0 {math.pi/2} {yaw}')
        wheel.append(copy.deepcopy(wheel_link.find('inertial')))
        wheel.append(copy.deepcopy(wheel_link.find('collision')))
        for name_joint, parent, child, axis in [('slide', 'world', 'guide', '1 0 0'),
                                              ('normal', 'guide', 'wheel', '0 0 1')]:
            guide_joint = element(model, 'joint', name=name_joint, type='prismatic')
            element(guide_joint, 'parent', parent)
            element(guide_joint, 'child', child)
            axis_node = element(guide_joint, 'axis')
            element(axis_node, 'xyz', axis, expressed_in='__model__')
            limit = element(axis_node, 'limit')
            element(limit, 'lower', -100)
            element(limit, 'upper', 100)
        publisher = element(model, 'plugin', filename='ignition-gazebo-joint-state-publisher-system',
                            name='ignition::gazebo::systems::JointStatePublisher')
        element(publisher, 'topic', f'/friction_probe/{name}')
    ET.indent(root)
    world_path = args.output_dir/'directional_probe.sdf'
    world_path.write_text(ET.tostring(root, encoding='unicode'))
    env = {**os.environ, 'IGN_PARTITION': 'friction_probe_'+uuid.uuid4().hex}
    processes = []
    streams = []
    try:
        log = (args.output_dir/'directional_probe.log').open('w')
        streams.append(log)
        server = subprocess.Popen(['ign', 'gazebo', '-s', '-v', '2', '--iterations', '4000',
                                   str(world_path)], env=env, stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        processes.append(server)
        for name in ('lateral', 'rolling'):
            stream = (args.output_dir/f'{name}_raw.json').open('w')
            streams.append(stream)
            processes.append(subprocess.Popen(['ign', 'topic', '-e', '--json-output', '-t',
                                               f'/friction_probe/{name}'], env=env, stdout=stream,
                                              stderr=log, start_new_session=True))
        # The server is paused until both transport subscribers can discover it.
        time.sleep(1)
        response = subprocess.run(['ign', 'service', '-s', '/world/friction_probe/control',
                                   '--reqtype', 'ignition.msgs.WorldControl', '--reptype',
                                   'ignition.msgs.Boolean', '--timeout', '10000', '--req',
                                   'pause: true, multi_step: 4000'], env=env, capture_output=True,
                                  text=True, timeout=15)
        assert response.returncode == 0 and 'true' in response.stdout, response
        server.wait(timeout=25)
        assert server.returncode == 0
    finally:
        for process in reversed(processes):
            stop(process)
        for stream in streams:
            stream.close()
    result = {'friction': config['wheel_friction'], 'slope_radians': .1, 'omni_drive_present': False}
    for name in ('lateral', 'rolling'):
        sample = None
        for sample in messages(args.output_dir/f'{name}_raw.json'):
            pass
        assert sample is not None, 'No physical joint measurement: '+name
        slide = next(j for j in sample['joint'] if j['name'] == 'slide')['axis1']
        result[name] = dict(position=float(slide['position']), velocity=float(slide['velocity']))
    assert result['lateral']['position'] > 1 and result['lateral']['velocity'] > .5, result
    assert abs(result['rolling']['position']) < .01 and abs(result['rolling']['velocity']) < .01, result
    result['passed'] = True
    (args.output_dir/'directional_result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
