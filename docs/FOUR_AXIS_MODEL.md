# 当前四轴模型与仿真适配

2026-10-27：已替换为桌面 `robot/robot.urdf` 21:01 导出的带质量版本。
桌面原文件保持不变；工程内只统一资源 URI，并按用户要求保留替换前的关节限位。
地形语义地图与自主导航继续暂缓。

## 模型与实际关节

统一入口：`description/config/desktop_robot.yaml`。10 个物理连杆、8 个活动关节、1 个固定关节，
总质量约 24 kg，1,291,547 个外观三角面。质量、重心和惯量使用本次 CAD 导出值，没有临时补值。
四轮的安装坐标、轮径和全向运动配置沿用原值，方向性摩擦仍为滚动方向 0.8、轮轴方向 0.02。
底盘继续使用原等效全向驱动，轮子有实际关节转动反馈。

```text
base_link
  └─ gimbal_big_yaw   → Link_10
       ├─ gimbal_small_yaw → Link_14
       │    └─ gimbal_pitch_link → Link_15
       │         └─ gimbal_link → Link_16
       └─ lidar_link (fixed) → Link_17
```

原导出中 `lidar_link` 是固定关节名，实际雷达连杆为 `Link_17`。
运行时额外提供一个同名 `lidar_link` TF 别名，与 `Link_17` 重合；URDF 的关节名和连杆名属于不同命名空间。

| 角色 | 当前 URDF 关节 | 物理子连杆 | 语义 TF | `/serial_bridge/joint_state` |
|---|---|---|---|---|
| 大 Yaw | gimbal_big_yaw | Link_10 | big_yaw_link | big_yaw_angle = +q |
| 小 Yaw | gimbal_small_yaw | Link_14 | small_yaw_link | yaw_angle = -q |
| 折叠 | gimbal_pitch_link | Link_15 | roll_link | roll_angle = -q |
| Pitch | gimbal_link | Link_16 | pitch_link | pitch_angle = -q |

新版大 Yaw 的正轴为底盘 +Z，小 Yaw 为 -Z，因此两个 Yaw 的反馈符号与旧导出相反。
折叠关节由旧 `gimbal_pitch_yaw` 改名为 `gimbal_pitch_link`，真实机构串联顺序不变。
全部语义 TF 都附着于实际子连杆，由真实关节反馈驱动，不重排机械结构。
Gazebo 中保留 `Link_17` 的固定关节、质量、显示和独立碰撞，不因 fixed-joint lumping 丢失雷达碰撞。

雷达挂载位姿取自本次固定关节：相对 `Link_10` 的 xyz 为
`[0.05575972, -0.16711026, 0.07746245]` m，rpy 为 `[0, 0.26180306, -1.57079633]` rad。
已验证它随大 Yaw 转动，小 Yaw、折叠和 Pitch 单独运动不会改变雷达相对大 Yaw 的安装关系。
当前已启用真实场景 GPU 扫描及 `/sim/points`（`sensor_msgs/PointCloud2`），frame 为 `lidar_link`。
扫描原点和坐标轴暂与 CAD `Link_17` 重合，随大 Yaw 运动；这不代替扫描中心的实测标定。
`desktop_robot.yaml` 的 `sensors.lidar` 是唯一配置入口，默认使用原工程的通用预览参数：
水平 360° × 360 点，垂直 -0.35～0.35 rad × 16 层，量程 0.1～12 m，10 Hz（仿真时间），
每帧 5,760 个采样点。无回波点允许为非有限坐标，尚未模拟指定型号的非重复扫描、噪声及逐点时间。
ROS 桥直接保留传感器帧与仿真时间戳，不将原始点云冒充已配准点云。
实时 RViz 预览已加入 `/sim/points`，Fixed Frame 为 `map`，按采样时间通过 TF 转换显示。

2026-10-28 已在雷达连杆 `Link_17` 上加入 200 Hz 虚拟 IMU，ROS 话题为 `/sim/imu`，
frame 为 `lidar_imu_link`，与雷达同位置同方向，外参为单位变换。
传感器的物理测量使用 m/s² 和 rad/s，姿态参考世界 ENU。
独立 `small_glim_sim.launch.py` 提供点云清洗/展平和仿真专用 LIO 输入配置；
安装关系、使用方式及与真值 TF 的边界见[虚拟 IMU 说明](VIRTUAL_IMU.md)。

## 保留限位和折叠目标

桌面此次导出的临时限位被替换为工程原有限位；力矩与速度上限也沿用原值：

| 关节 | 下限 / rad | 上限 / rad | effort | velocity / rad/s |
|---|---:|---:|---:|---:|
| gimbal_pitch_link | 0 | 1.414 | 10 | 1 |
| gimbal_link | -1.414 | 0.6 | 10 | 1 |

大、小 Yaw 保持 continuous。

| 姿态（原始 URDF rad） | 大 Yaw | 小 Yaw | gimbal_pitch_link | gimbal_link |
|---|---:|---:|---:|---:|
| 折叠 | 0 | 0 | 1.414 | -1.414 |
| 恢复 | 0 | 0 | 0 | 0 |

启动先恢复零位；每次变形先阻塞底盘并确认实际里程计停止，再递进机构目标。
目标速度上限为 0.5 rad/s，同时受 URDF 速度限值约束。
四个机构轴的实际位置误差全部 ≤ 0.04 rad、实际角速度全部 ≤ 0.08 rad/s 并持续 0.2 s，才允许行驶。
正常行驶继续检查实际姿态和反馈时效。折叠/恢复期间的速度请求被阻塞，不会缓存到完成后执行。
恢复到位时 Pitch 仍有约 -0.0185 rad 的重力静差，处于现有到位容差内，尚未做精密伺服补偿。

沿用现有接口：`RoboCmd.mode=3` 折叠、`4` 恢复；`transform_state=3/5` 动作中、`4` 就绪、`6` 故障。
`JointState.transformed` 只有全部实际到位后才更新为 3 或 4。
动作 10 s 未完成进入 FAULT；重复同一指令不会刷新超时。反馈丢失、超时、时钟异常或断电会阻塞行驶。
保留 0.3 s 反馈超时和 0.01 s 的仿真时钟未来容差。

## 随关节降低的碰撞模型

四轮继续使用与轮轴对齐的圆柱。底盘和五个机构/雷达连杆使用各自外观网格的保守凸包，
共 4,642 个碰撞三角面，替代旧的大包围盒。凸包位于对应物理连杆坐标系，
随关节的每个中间角度自动运动；没有按状态隐藏碰撞，也没有缩小到实体内部。
固定在大 Yaw 上的雷达碰撞随大 Yaw 转动，不随末级折叠轴回缩。

已逐顶点检查外观网格被碰撞几何覆盖；轮圆柱的最大近似误差约 2.3 微米，处于检查容差内。
运行时 URDF 与 Gazebo SDF 从同一套碰撞配置生成，RViz 勾选 Collision 可检查实际使用的简化形状。

| 姿态 | 外观总高度 / m | 碰撞总高度 / m |
|---|---:|---:|
| 零位/恢复目标 | 0.413728 | 0.413728 |
| 折叠目标 | 0.279437 | 0.279437 |

静态检查同时输出 17 个中间姿态的碰撞包络。
在独立 Gazebo 物理测试中，0.30 m 净高、1.8 m 长的低顶通道阻挡直立机器人并产生真实顶棚接触；
折叠机器人完整穿过该通道，顶棚接触数为 0。测试只在隔离世界进行，不改比赛场地或语义地图。

## 启动与键盘

```zsh
cd /home/luojiafox/lfsentry_ws26/src/LF_Simulation
./start_sim.sh
```

自动构建、检查模型，再打开比赛场景与键盘终端。`F/f` 折叠、`R/r` 恢复，
`i` / `,` 前后移动，`j` / `l` 原地转向，`Shift+J` / `Shift+L` 平移，`k` 或空格停车。
关闭任一窗口会清理本次会话；也可 `./start_sim.sh --stop`。

原生启动入口与 C++ RobotBase / Controller / Actuator-Sensor / gz_module 分层保持：

```zsh
source /opt/ros/humble/setup.zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 launch simulator rmuc_2027.launch.py
# 空场景
ros2 launch simulator bringup_sim.launch.py \
  model_config:=package://description/config/desktop_robot.yaml z:=0.20
# 已启动仿真的实际关节 / TF / 碰撞预览
ros2 launch description robot_preview.launch.py live:=true
# 检查原始雷达数据；10 Hz 按仿真时间计，实际刷新速度受仿真运行速度影响
ros2 topic echo /sim/points --once --field header
ros2 topic hz /sim/points
# 独立键盘
ros2 run gz_base teleop_imported.py --ros-args \
  -r cmd_vel:=/sim/manual_cmd_vel -p use_sim_time:=true
# 可重复的资源、惯量、碰撞覆盖与折叠包络检查
ros2 run description check_robot --output /tmp/four_axis_model.json
```

## 验证与后续信息

原生链路已测得前进/横移约 0.200 m/s、旋转约 0.300 rad/s；四轮有实际转动，
0.15 m/s 前进时轮角速度约 ±1.63 rad/s。独立逐轴激励验证了反馈符号和雷达挂载关系。
非法帧/时间戳/NaN、速度超时、断电停车、动作到位握手均通过。
旋转时约 0.016 m/s 的侧向偏移仍是现有等效驱动的限制，不能当作逐滚子接触验证。

另对新网格抽样 21 个非相邻连杆相交姿态。旧 `base_link / Link_11` 配合区域对应新 `base_link / Link_14`，
此前用户已要求忽略该模型问题；原始检测记录仍保留。
折叠极限还检出 `base_link / Link_16`、`Link_14 / Link_16` 等内部网格相交，
其中 `Link_14 / Link_16` 的三角网格接触深度定位值约 3.1 mm。
这不是经过 CAD/实物确认的实体穿透量，需机械确认允许配合或真实干涉。
仿真沿用原设置未开启模型内部自碰撞；外部顶棚接触测试不能认证内部全行程机械安全。
没有为消除这些相交而改动用户指定的关节限位、零位或网格。

仍未知的实车零位偏移、安全范围、实车轮速上限和云台 IMU 安装保持 `null`。
瞄准与自主导航仍未开启；雷达扫描点云已启用，实际雷达规格和扫描中心仍待确认。

## 备份与证据

替换前 98 个源码/配置/旧模型文件及前后桌面输入均已独立校验备份：
`/home/luojiafox/lfsentry_ws26/backups/before_model_replacement_20261027_205934/`。
最新带质量输入为 `desktop_with_mass_input.tar.gz`；旧模型和最初缺质量的输入单独保留。

验证目录：`/home/luojiafox/lfsentry_ws26/validation/model_replacement_20261027_205934/`。
包含资源/限位映射清单、凸包生成记录、静态检查、实际运动与折叠结果、逐轴/雷达 TF 测试、
低顶通道接触结果、FCL 原始相交记录和构建日志。之前导出的历史适配数据见 `FOUR_AXIS_ADAPTATION.md`。
