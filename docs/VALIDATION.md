# 2026-10-19 本机迁移后的构建和默认演示排查

当前工作区为 `/home/luojiafox/lfsentry_ws27`，使用 ROS 2 Humble / Gazebo Fortress。

发现并处理了两个问题：

- 原工作区从 `lfsentry_ws` 移到 `lfsentry_ws27` 后，CMake 缓存、Makefile 和安装环境仍含旧绝对路径。复现普通 `colcon build` 时 6 个包立即失败。将旧 `build/install/log` 移入备份，再从仅加载 `/opt/ros/humble` 的环境重新构建，19 个包全部通过，耗时约 93 秒。
- 导航包未设置默认构建类型，普通构建的 `CMAKE_BUILD_TYPE` 为空，编译参数没有优化选项。演示能过洞和恢复，但出洞后 MPC Follow 每次约 0.96–1.09 秒，超过 30 ms 控制周期和 0.4 秒指令历史超时，机器人停在约 `(4.27, 1.99)` 并反复重规划。修改 `LFSentryNav27/nav_executor_omni/CMakeLists.txt`：仅在未指定单配置构建类型时默认 Release，保留调用方显式选择。重新执行普通 `colcon build`：19 个包成功，约 28.3 秒；随后原命令增量构建仍为 19 个包成功，约 1.62 秒。

启动使用 `ROS_LOCALHOST_ONLY=1`，只加载 Humble 和本工作区，不继承 `Sim_ref/rmoss2/install` 的同名包。

本轮实测结果：

- 默认 `ros2 launch simulator hole_demo.launch.py` 的 Gazebo GUI 已显示实体场景和机器人。
- `smoke_hole.py` 返回 0，确认变形、穿过实体洞口和恢复。导航日志完整经历 `PREPARING → PASSING → STRAIGHT → RESTORING → complete → fixed goal reached → FIXED hold`。目标接收至 FIXED hold 约 7.43 秒。
- 定点后位置约 `(4.8448, 1.9944)`，距 `(5, 2)` 约 0.1553 m，位于现有 Hold 的 `goal_deadzone: 0.2` 内；机构为正常形态 4，变形状态 READY=4，速度接近零。此次未收紧既有导航到达精度参数。
- 5 秒内收到约 244 帧里程计、250 帧关节反馈、250 帧状态反馈和 50 帧雷达点云；每帧点云 5760 点，坐标系 `lidar_link`。
- 修复后的演示未再出现 MPC 求解超时或指令输出间隔超时日志；首次全局规划约 53.12 ms。
- `colcon test --packages-select gz_plugins --ctest-args -R test_omni_kinematics --return-code-on-test-failure`：3 项 GTest 用例全部通过；`colcon test-result` 汇总为 4 项、0 errors、0 failures、0 skipped（包括 CTest 包装结果）。

本节为迁移前的验证，记录保存在原 ws27 的 [artifacts/lfsim_check_20261019](/home/luojiafox/lfsentry_ws27/artifacts/lfsim_check_20261019)，包括修复前后日志、最终反馈和截图。
对应备份保存在原 ws27 的 [backups/lfsim_build_repair_20261019_194809](/home/luojiafox/lfsentry_ws27/backups/lfsim_build_repair_20261019_194809)：LFSim27 源码压缩包的 591 个普通文件已逐项与原文件核对，`manifest.json` 含 SHA-256；另存导航 CMakeLists.txt 修改前副本和旧构建/安装/日志目录。

CMake 4 与 Humble/PCL 的策略及弃用警告、Gazebo Qt 警告和 KDL 根链接惯量警告仍存在，本轮没有将警告全部清零。默认路径还产生一条约 0.001512 m/s 的速度软约束警告，演示完整通过。此验证仍为占位模型与真值定位的仿真验证。

# 2026-09-30 按 rmu_gazebo_simulator 分层恢复后的验证

本次验证对象为 C++ `sentry_robot_base`，控制链使用恢复的 `Controller → Actuator/Sensor → gz_module → Gazebo Transport`。之前的 Python `sentry_base` 已从源码、构建和安装目录移除。

环境：ROS 2 Humble、Gazebo Fortress、CMake 4；本机图形上下文 :0，Gazebo 服务端模式。

- 将 gz_base、description、simulator 的旧 build/install 移至备份后，在工作区根目录直接执行 `colcon build`：19 个包全部成功，耗时约 25.6 s。
- `ros2 pkg executables gz_base`：包含 `sentry_robot_base` 及四个原生消息测试脚本，没有旧 Python sentry_base。
- `ros2 component types`：正确注册 `gz_base::SentryRobotBaseNode`。
- `smoke_sentry.py`：C++ 模块实测前进 vx=0.300、横移 vy=0.300 m/s、旋转 omega=0.400 rad/s；变形/恢复 BLOCKED → READY、超时、错误坐标系、过旧时间戳、NaN 命令停车及雷达点云检查全部通过。
- 云台：发布原生 `interfaces/ShootCmd`，由 IgnGimbalImu → GimbalController PID → IgnGimbalActuator 控制；目标世界系 yaw=0.5、pitch=0.2 rad，实测约 0.500014、0.200000 rad。
- `smoke_hole.py`：原导航自主规划实体洞口路径，经过 PREPARING → PASSING → STRAIGHT → RESTORING → complete，最终进入 FIXED hold；正常/折叠模型高约 0.40/0.20 m，洞口净高 0.25 m、宽 0.8 m。
- 传感器 ROS bridge 只有 joint_states、点云及独立 clock bridge；底盘、云台、Roll/大Yaw命令和 odometry 都通过 gz_module 直接连接 Gazebo。

射击、灯条模块已恢复、适配并编译，临时模型未装配炮管/灯条插件，尚未验证相应物理效果。裁判节点为原生接口的固定示例反馈；没有实现完整比赛判罚。没有进行实车标定或真实传感器定位验证。

修改前原始备份：`backups/lfsim_before_interfaces_20260930_193311/sources.tar.gz`（874 个条目）。
本轮恢复前备份：`backups/lfsim_before_restore_modules_20260930_195014/sources.tar.gz`（833 个条目），另含旧 build/install 目录；两份源码备份均已生成 SHA256SUMS。

完整工作区路径为 `/home/luojiafox/lfsentry_ws`。接口消息定义未修改。
