#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Terminal manual driving plus confirmed fold/restore commands for imported robots."""
import json
import sys
import threading

import rclpy
from geometry_msgs.msg import TwistStamped
from interfaces.msg import RoboCmd
from std_msgs.msg import String
from teleop_twist_keyboard import (
    getKey, moveBindings, restoreTerminalSettings, saveTerminalSettings, speedBindings,
)


def main():
    if not sys.stdin.isatty():
        raise SystemExit('请在可输入的终端中启动键盘控制。')
    settings = saveTerminalSettings()
    rclpy.init()
    node = rclpy.create_node('robot_keyboard_control')
    frame = node.declare_parameter('frame_id', 'chassis_link').value
    speed = node.declare_parameter('speed', 0.15).value
    turn = node.declare_parameter('turn', 0.25).value
    velocity = node.create_publisher(TwistStamped, 'cmd_vel', 10)
    mode_topic = node.declare_parameter('mode_topic', '/nav_executor_omni/chassis_cmd').value
    mode = node.create_publisher(RoboCmd, mode_topic, 10)
    selector = node.create_publisher(String, '/sim/control_mode', 10)
    state = {}
    previous = None

    def status(message):
        nonlocal previous
        try:
            value = json.loads(message.data)
        except (ValueError, TypeError):
            return
        state.update(value)
        current = (value.get('transform_state'), value.get('transformed'))
        if current == previous:
            return
        previous = current
        labels = {0: '等待有效反馈', 2: '姿态尚未稳定', 3: '折叠中，底盘停车',
                  5: '恢复回零中，底盘停车', 6: '动作故障，底盘停车'}
        label = ('折叠到位，可手动行驶' if current[1] == 3 else '恢复到位，可手动行驶') \
            if current[0] == 4 else labels.get(current[0], '等待就绪')
        print('\r\n[状态] '+label, flush=True)

    subscription = node.create_subscription(String, '/sim/model_status', status, 10)
    previous_navigation = None
    def navigation_status(message):
        nonlocal previous_navigation
        try: value = json.loads(message.data)
        except (ValueError,TypeError): return
        current = tuple(value.get('reasons',[]))
        if current == previous_navigation: return
        previous_navigation = current
        labels = {'semantic_map_missing':'等待语义地图','localization_unavailable':'等待底盘定位',
                  'global_registration_unavailable':'等待场地定位','perception_unavailable':'等待环境感知',
                  'robot_feedback_unavailable':'等待机器人反馈','power_disabled':'动力关闭',
                  'transform_timeout':'变形动作超时'}
        print('\r\n[导航] '+('自动行驶条件已就绪，按 A 选择自动' if not current else
              '、'.join(labels.get(reason,reason) for reason in current)),flush=True)
    navigation_subscription = node.create_subscription(String,'/sim/integration_status',navigation_status,10)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    def publish(x=0., y=0., angular=0.):
        message = TwistStamped()
        message.header.frame_id = frame
        message.header.stamp = node.get_clock().now().to_msg()
        message.twist.linear.x = float(x)
        message.twist.linear.y = float(y)
        message.twist.angular.z = float(angular)
        velocity.publish(message)

    print('Gazebo 键盘控制（先点击此终端，使用英文输入）\n'
          'F / f：折叠    R / r：恢复四轴零位\n'
          'i：前进    ,：后退    j / l：原地左 / 右转\n'
          'Shift+J / L：左 / 右平移    k / 空格：停车\n'
          '集成模式下：A 自动，M 手动；运动键、停车或 F/R 均接管为手动\n'
          'q / z：整体加 / 减速    w / x：线速度加 / 减    e / c：转速加 / 减\n'
          '按住运动键行驶；松键后指令将在 0.5 秒超时。Ctrl+C 退出。\n', flush=True)
    x = y = angular = 0.
    try:
        while rclpy.ok():
            key = getKey(settings)
            if not key or key == '\x03':
                break
            if key.lower() in ('a', 'm'):
                x = y = angular = 0.
                selector.publish(String(data='auto' if key.lower() == 'a' else 'manual'))
                if key.lower() == 'm': publish()
                print('\r\n已请求'+('自动导航（须地图及定位就绪）' if key.lower() == 'a' else '手动控制'), flush=True)
                continue
            if key.lower() in ('f', 'r'):
                x = y = angular = 0.
                publish()
                mode.publish(RoboCmd(mode=3 if key.lower() == 'f' else 4))
                print('\r\n已请求'+('折叠' if key.lower() == 'f' else '恢复四轴零位')+
                      '；实际到位后才允许行驶。', flush=True)
                continue
            if key in moveBindings:
                x, y, _, angular = moveBindings[key]
            elif key in speedBindings:
                speed *= speedBindings[key][0]
                turn *= speedBindings[key][1]
                print(f'\r\n速度 {speed:.3f} m/s，转速 {turn:.3f} rad/s', flush=True)
            else:
                x = y = angular = 0.
            if state.get('manual_motion_ready', False):
                publish(x*speed, y*speed, angular*turn)
            else:
                x = y = angular = 0.
                publish()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            publish()
            rclpy.shutdown()
        spinner.join(timeout=2.)
        node.destroy_node()
        restoreTerminalSettings(settings)


if __name__ == '__main__':
    main()
