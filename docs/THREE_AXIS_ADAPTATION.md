# 新版三轴模型基础适配

这是先前共用 Yaw 模型的历史适配记录。当前模型已新增独立大 Yaw，最新配置、反馈和验证见[四轴适配说明](FOUR_AXIS_ADAPTATION.md)。

2026-10-25：用户确认三个机构依次为共用大/小 Yaw、折叠 Roll、瞄准 Pitch，并要求尚未确定的标定全部设置为未知。本次完成基础驱动、反馈、TF 和实测启动姿态保持；折叠、恢复、瞄准及传感器功能保持禁用。

## 配置入口

新版模型的唯一配置入口为 [`description/config/desktop_robot.yaml`](../description/config/desktop_robot.yaml)。

| 内容 | 当前状态 |
|---|---|
| 四轮关节、轮轴方向、轮心与半径 | 从新版 URDF / STL 提取，已接入 OmniDrive |
| 机构职责 | 用户确认：`gimbal_base_link` 为共用 Yaw，`gimbal_pitch_link` 为折叠 Roll，`gimbal_link` 为 Pitch |
| 折叠、恢复目标角 | `null`，未知 |
| 各机构安全范围、实车零位偏移 | `null`，未知 |
| 实车轮速上限 | `null`，未知 |
| 雷达、云台 IMU 的父连杆、位置、朝向 | `null`，未知 |
| 仿真运行限幅 | 线速度 0.3 m/s、角速度 0.5 rad/s、轮速 8 rad/s；属于软件运行设置，不是实车标定值 |

`calibration` 下的所有叶节点均为 `null`，没有以零值替代未知标定。URDF 和 8 个 STL 保留原内容；配置记录其哈希，几何输入改变后会拒绝沿用旧轮参数和碰撞元数据。

## 启动和手动运动

原 2027 场景入口保持不变，现已在场景配置中选择新版模型：

```zsh
cd /home/luojiafox/lfsentry_ws26
source /opt/ros/humble/setup.zsh
./tools/build_lfsim27.sh
source install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 launch simulator rmuc_2027.launch.py
```

另开终端，加载同一工作区环境，使用独立手动话题发送低速指令：

```zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 topic pub --use-sim-time -r 20 /sim/manual_cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: chassis_link}, twist: {linear: {x: 0.2}}}'
```

Ctrl+C 停止发布后，底盘命令会在 0.5 s 仿真时间后超时归零。平地可停车；2027 场地上仍有约 0.05 m/s 的坡向漂移，不能据此认为已具备坡面位置保持。手动话题与导航命令分开，未标定时不接收 `/nav_executor_omni/cmd_vel`。

在空场景测试新版模型时：

```zsh
ros2 launch simulator bringup_sim.launch.py headless:=true z:=0.20 \
  model_config:=package://description/config/desktop_robot.yaml
```

默认空场景和 `hole_demo` 继续使用原占位模型；其四轴变形控制流程保留。

## 控制和反馈

继续使用原来的 C++ `RobotBase -> Controller -> Actuator/Sensor -> gz_module -> Gazebo Transport` 分层，复用现有 `interfaces`，没有增加消息包或用 Python 节点替换控制器。

- `ChassisController` 负责带时间戳的手动速度校验，`IgnChassisActuator` 连接原 OmniDrive。
- 新增 `ThreeAxisController` 作为三个机构位置执行器的单一拥有者；共用 Yaw 不会同时被大 Yaw 位置控制与小 Yaw 速度控制争用。
- 启动后从真实关节反馈捕获当前姿态并保持。这个目标是实测启动姿态，不被标为已知恢复角。
- 只有三个机构反馈、里程计均新鲜且姿态保持误差在容差内，手动底盘才允许接收指令。缺少完整反馈、掉电或非法速度消息都会阻止运动。
- 原四轴 `TerrainController`、`GimbalController` 和全部 `gz_module` 继续服务于旧模型。

| 话题 | 新版语义 |
|---|---|
| `/joint_states` | 7 个原始 URDF 关节的实际角度和速度 |
| `/serial_bridge/joint_state` | 映射后的实际机械角；`transformed=0` 表示形态未知 |
| `/serial_bridge/chassis_status` | 实际底盘速度；`transform_state=0` 表示导航禁用 |
| `/sim/odom`、`/chassis/motion` | Gazebo 实测位姿、底盘系速度 |
| `/sim/model_status` | JSON 状态，包含手动就绪、姿态保持、各功能开关和完整的未知标定字段 |
| `/sim/manual_cmd_vel` | 当前唯一启用的底盘速度指令入口 |

反馈符号按模型轴向转换：`big_yaw_angle=yaw_angle=-q(gimbal_base_link)`，`roll_angle=-q(gimbal_pitch_link)`，`pitch_angle=q(gimbal_link)`。前两个 Yaw 字段是同一物理关节的测量别名，不能相加；这些值使用 URDF 零位，不是实车标定零位。

TF 使用真实 7 关节 URDF，并在运行时添加重合的 `chassis_link -> base_link` 固定坐标别名，连接原底盘坐标接口。`robot_state_publisher` 是这套关节 TF 的发布者，不应叠加旧四轴 TF 维护器。由于 IMU/雷达安装未知，新版不生成对应传感器、点云桥接或 `imu_world` 安装关系。

## 未知功能的处理

折叠/恢复请求以及瞄准请求会被明确拒绝，保持已有实测姿态；不会发布 `BLOCKED -> READY` 或形态 3/4 来表示一次并未发生的动作。射击也关闭。

后续补齐标定后，需要继续接入并验证折叠、瞄准和传感器控制。仅把 `null` 改成数字不会自动开放这些功能。此前发现的大角度网格干涉仍需按 [运动检查记录](ROBOT_MOTION_VALIDATION.md)处理，不能直接采用 URDF 极限作为安全限位。

## 本次验证

| 检查 | 结果 |
|---|---|
| 全工作区构建和增量构建 | 19 包成功 |
| 两种模型的 URDF / SDF | 均通过解析和结构检查 |
| 新版原生 C++ 驱动链 | 前进、横移约 0.200 m/s；旋转初测约 0.278 rad/s，追加稳态检查约 0.300 rad/s |
| 反馈与 TF | 原始 7 关节、映射字段、共用 Yaw、`map -> Link_7` 和底盘坐标别名验证通过 |
| 停车和许可 | 超时、错误 frame、旧时间戳、NaN、断电阻止运动均通过 |
| 未知功能 | 折叠/恢复/瞄准请求未改变保持目标，标定仍全为 null，导航与传感器保持禁用 |
| 缺失反馈注入 | 故意断开编码器反馈后，手动指令无法移动机器人，也不发布伪造关节测量 |
| 原 2027 入口 | 默认加载新版；文档中的 CLI 指令实测前进约 0.201 m/s，同时有约 -0.052 m/s 坡向速度 |
| 原模型回归 | `smoke_sentry.py` 的变形握手、三轴速度、非法命令停车与真实雷达点云全部通过 |

测试使用独立 ROS 域和 Gazebo partition；验证进程结束后均关闭。证据目录：

```text
/home/luojiafox/lfsentry_ws26/validation/three_axis_adaptation_20261025_163444/
```

其中 `native_flat_result.json`、`missing_feedback_result.json`、`native_rmuc2027_result.json`、`yaw_gate_diagnostic.json`、`legacy_smoke.log` 和构建日志分别记录各项结果。

适配前源码备份：

```text
/home/luojiafox/lfsentry_ws26/backups/before_three_axis_adaptation_20261025_162507/
```

压缩包已逐文件验证，可用目录内的 `archive.sha256` 复核。
