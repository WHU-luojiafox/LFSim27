# Gazebo robot base

参考 `Sim_ref/rmoss2/rmu_gazebo_simulator` 调用的 `Rmua19RobotBaseNode`，由 C++ `SentryRobotBaseNode` 组装原有的执行器、传感器、控制器和反馈发布器。

- `include/gz_base/hardware_interface.hpp`：`Actuator<T>`、`Sensor<T>`、`DataSensor<T>`。
- `src/gz_module/`：底盘、云台、射击、灯条、编码器、IMU、里程计模块；新增 `gz_joint_actuator` 控制 Roll / 大 Yaw。
- `chassis_controller.cpp`：底盘系 TwistStamped、时间戳/有限值检查、超时停车。
- `gimbal_controller.cpp`：原生 ShootCmd 的 IMU 世界系目标角，经 PID 输出关节速度。
- `terrain_controller.cpp`：RoboCmd 模式 3/4、实际编码器到位和 BLOCKED → READY。
- `shooter_controller.cpp`：原生 ShootCmd 的 0/1/2 模式转换为内部发弹请求；速度和频率为参数。
- `odometry_publisher.cpp`：真实 Gazebo 采样时间的 odom / 底盘速度和 TF。

启动：`ros2 launch simulator bringup_sim.launch.py`。单独运行节点为 `ros2 run gz_base sentry_robot_base`；通常应通过 launch 加载匹配的模型与 `base_params.yaml`。

全部 ROS 自定义消息来自 `interfaces`。`actuator_data.hpp` 的 `GimbalVelocity` / `ShootRequest` 是库内数据类型，不是另一个 ROS 消息包。射击、灯条的物理效果还需要实际模型装配对应的现有插件。
