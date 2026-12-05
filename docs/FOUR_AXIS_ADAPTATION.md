# 新增独立大 Yaw 的四轴适配

2026-10-27：此文保留旧导出的历史记录。当前模型已替换为 10 link 的带质量版本，
折叠关节改名为 gimbal_pitch_link，雷达固定在大 Yaw 下，碰撞改为随连杆运动的凸包。
当前关节符号、限位、折叠包络与验证结果以[当前四轴模型说明](FOUR_AXIS_MODEL.md)为准。

2026-10-25：已导入桌面 21:56 重新导出的模型。当前为 9 个连杆、8 个活动关节，包含四轮和四个机构轴，总质量仍为 24 kg。大、小 Yaw 为独立连续关节，原来共用同一测量的映射已分离。

2026-10-26 更新：四轮已加入方向性摩擦，配置及当前接触/坡面测试结果见[方向性摩擦说明](DIRECTIONAL_FRICTION.md)。本文下方的适配数据记录的是加入摩擦前的版本。

同日模型接入更新：补齐四轴语义 TF、静态检查工具、实时 RViz 预览和明确的行驶阻塞原因；最新网格相交与待确认模型参数见[四轴模型接入](FOUR_AXIS_MODEL.md)。

同日后续更新：用户确认两组关节限位及折叠/恢复姿态，现已接通四轴到位检查和先停车后变形。
本文下方“全部标定为 null、折叠禁用”是早期适配状态；当前行为与实测结果以[四轴模型接入](FOUR_AXIS_MODEL.md#折叠和恢复)为准。

## 机构与反馈

保留原 URDF 的实际连接顺序：

```text
base_link
  -> gimbal_big_yaw   -> Link_10
  -> gimbal_small_yaw -> Link_11
  -> gimbal_pitch_yaw -> Link_12
  -> gimbal_link      -> Link_13
```

上图每一行接续上一行的子连杆；四轮仍各自连接 `base_link`。

| 角色 | URDF 关节 | 实际父/子连杆 | `/serial_bridge/joint_state` |
|---|---|---|---|
| 大 Yaw | `gimbal_big_yaw` | base_link / Link_10 | `big_yaw_angle=-q_big` |
| 小 Yaw | `gimbal_small_yaw` | Link_10 / Link_11 | `yaw_angle=+q_small` |
| 折叠 Roll | `gimbal_pitch_yaw` | Link_11 / Link_12 | `roll_angle=-q_fold` |
| Pitch | `gimbal_link` | Link_12 / Link_13 | `pitch_angle=-q_pitch` |

符号按新版关节轴向转换：零位时，大 Yaw 的正轴在底盘系约为 -Z，小 Yaw 约为 +Z。`/joint_states` 保留未经归一化的 8 个原始 URDF 关节测量。上述反馈使用模型零位，未引入实车标定偏移。

完整关节 TF 由 `robot_state_publisher` 按原 URDF 发布，沿用运行时的 `chassis_link -> base_link` 重合坐标别名。不要叠加按旧机构顺序生成的 TF 维护器。

## 配置与控制

唯一模型配置入口仍为 [`description/config/desktop_robot.yaml`](../description/config/desktop_robot.yaml)，类型更新为 `urdf_four_axis`。`roles.big_yaw`、`roles.yaw` 分别绑定两个真实关节，`yaw_shared=false`。

保留原 C++ `RobotBase -> Controller -> Actuator/Sensor -> gz_module -> Gazebo Transport` 分层及现有 `interfaces`。姿态保持器统一为 `ImportedPoseController`，按真实轴数管理三个或四个机构位置执行器，每个关节只有一个保持目标。四个反馈均新鲜且姿态误差在容差内，手动底盘才允许行驶。

URDF、9 个引用网格、碰撞元数据和哈希均已更新。桌面残留但未被新版引用的 `Link_5/6/7.stl` 未导入项目。几何校验新增了“每个活动关节必须被轮或机构角色唯一覆盖”的约束，避免新增轴被旧配置遗漏。

标定继续按用户要求全部为 `null`，包括新增大 Yaw 的安全范围和实车零位偏移。当前仍只启用四轮手动控制、实际关节反馈、TF 和启动实测姿态保持；折叠、恢复、瞄准、导航、雷达和云台 IMU 功能保持禁用。`transform_state=0`、`transformed=0`，不会把未知姿态报告为已恢复或已折叠。

## 启动

原入口和手动速度话题不变：

```zsh
cd /home/luojiafox/lfsentry_ws26
source /opt/ros/humble/setup.zsh
./tools/build_lfsim27.sh
source install/setup.zsh
ROS_LOCALHOST_ONLY=1 ros2 launch simulator rmuc_2027.launch.py
```

另开终端：

```zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
ROS_LOCALHOST_ONLY=1 ros2 topic pub --use-sim-time -r 20 \
  /sim/manual_cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: chassis_link}, twist: {linear: {x: 0.2}}}'
```

`ros2 topic echo --once /sim/model_status` 可查看四轴数量、大小 Yaw 是否共用、手动就绪和未知标定状态。

## 验证结果

| 项目 | 本次结果 |
|---|---|
| URDF / SDF | 解析和结构校验通过，四个机构位置控制器对应四个真实关节 |
| 惯量与资源 | 质量为正，惯量正定并满足主惯量三角不等式；9 个 STL 及引用完整，总质量约 24 kg |
| 平地原生 C++ 链路 | 前进 0.20001 m/s，横移 0.20001 m/s，旋转 0.30000 rad/s |
| 许可与停车 | 超时、错误 frame、旧时间戳、NaN、断电、未知功能拒绝均通过 |
| 大 Yaw 单独激励 | 原始大 Yaw 约 +0.12000 rad、小 Yaw 约 0；反馈分别约 -0.12000 rad、0 |
| 小 Yaw 单独激励 | 原始大 Yaw 约 0、小 Yaw约 +0.18000 rad；反馈分别约 0、+0.18000 rad |
| 两轴同时激励 | 大 Yaw +0.12000 rad、小 Yaw -0.18000 rad；反馈约 -0.12000 rad、-0.18000 rad，未串用 |
| 只缺大 Yaw 反馈 | 从真实 8 关节测量中仅删除大 Yaw，转发其余 7 个；原生控制链未就绪，底盘指令不能产生运动 |
| 原 2027 入口 | 默认加载四轴模型，8 个原始关节与 Link_10～Link_13 TF 均通过检查；手动前进约 0.201 m/s |
| 原占位模型回归 | 变形握手、三轴运动、非法命令停车和雷达点云均通过 |
| 全工作区构建及增量构建 | 19 包均成功 |

大、小 Yaw 的非零激励只在隔离诊断中临时重定向保持器输出后进行，测量来自实际 Gazebo 关节，并经过原生 C++ 编码器映射。返回启动角后，手动就绪恢复；正式模型配置没有因此开放未知标定的机构命令。

上述适配测试沿用简化碰撞和等效全向驱动，不能代表逐滚子接触或实车执行器验证。加入方向性摩擦前，2027 场景零速后的坡向漂移约 0.051 m/s；更新后的实测见前述方向性摩擦说明。新版修改了机构连杆和限位，旧三轴模型的干涉角度不能直接沿用；本次没有确认四轴全行程安全范围，也未启用自主导航。

## 备份与证据

适配前源码及本次桌面输入已逐文件验证并备份：

```text
/home/luojiafox/lfsentry_ws26/backups/before_four_axis_adaptation_20261025_215937/
```

使用目录中的 `archive.sha256` 可独立复核。验证记录：

```text
/home/luojiafox/lfsentry_ws26/validation/four_axis_adaptation_20261025_220054/
```

其中包含来源校验和、几何摘要、生成的 SDF/URDF、`normal_result.json`、`independent_yaw_result.json`、`missing_big_yaw_result.json`、`map_result.json`、旧模型回归日志及构建日志。全部诊断进程在结束后关闭。
