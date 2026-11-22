# LFSim27：钻洞哨兵导航仿真

ROS 2 Humble / Gazebo Fortress。参考本机 `Sim_ref/rmoss2/rmu_gazebo_simulator` 的世界加载、模型生成、实体生成、ROS/Gazebo 桥接与 TF 发布流程，并复用 `Sim_ref/rmoss2` 的参数化全向轮模型生成器和 OmniDrive。保持独立 ROS 包：

| 包 | 职责 |
|---|---|
| `description` | 参数化占位模型与导入 URDF、碰撞元数据及 TF |
| `simulator` | 场景资源安装、启动、匹配的钻洞演示场景与地图 |
| `gz_base` | C++ RobotBase 组装 Controller、gz_module 执行器与传感器 |
| `gz_plugins` | 全向轮运动、保留的发射与灯条插件 |
| `gz_bridge` / `gz_cam` | 位姿、RFID 与相机接口桥接 |
| `sdformat_tools` | 保留的 SDF 工具 |

接口直接使用 `LFSentryCommon27/interfaces`，不增加另一套消息包。保留参考实现的 `Actuator / Sensor`、`gz_module`、Controller 和 RobotBase 分层，在其上适配哨兵协议。导入的历史机器人资源保留，但包含 `MecanumDrive2` 的旧模型不是当前可启动模型。

## 与参考实现对应的结构

```text
bringup_sim.launch.py
 ├─ gazebo.launch.py          世界、Gazebo 服务、clock bridge
 ├─ spawn_robots.launch.py    模型生成、spawn、robot_state_publisher、传感器 bridge
 │   └─ sentry_robot_base     C++ RobotBase，负责组装：
 │       ├─ ChassisController → IgnChassisActuator → OmniDrive
 │       ├─ GimbalController → IgnGimbalActuator → 小 Yaw / Pitch 速度插件
 │       ├─ TerrainController → IgnJointActuator → 大 Yaw / Roll 位置插件
 │       ├─ ShooterController → IgnShootActuator
 │       ├─ IgnGimbalEncoder / IgnGimbalImu → Sensor 回调
 │       ├─ IgnOdometry → OdometryPublisher → odom、motion、TF
 │       └─ IgnLightBarCmd ← 机器人颜色与供电状态
 └─ referee_system.launch.py  interfaces RobotStatus / CompStage 示例反馈
```

`gz_module` 中的原有七个模块均保留并参与构建，新增 `gz_joint_actuator` 供大 Yaw / Roll 使用。执行器直接使用 Gazebo Transport；`ros_gz_bridge` 负责时钟和标准传感器消息。Gazebo 传感器数据经过线程安全的 DataSensor 缓冲，在 ROS executor 中派发给 Controller，保留实际采样时间，防止旧反馈被当作新数据。

`sim.launch.py` 是 `bringup_sim.launch.py` 的简写入口。`gz_world.yaml` 保留参考包的 world → robots 配置结构；当前原生导航话题面向单机器人。

## 构建与启动

在工作区根目录执行，不能在 `src` 目录执行构建：

```zsh
cd /home/luojiafox/lfsentry_ws26
source /opt/ros/humble/setup.zsh
./tools/build_lfsim27.sh
source install/setup.zsh
ros2 launch simulator hole_demo.launch.py
```

演示默认同时启动 Gazebo、桥接、机器人状态发布、仿真底盘、现有 `map_server` 和 `nav_executor_omni`。机器人初始位置 `(1, 2)`，洞口中心 `(3, 2)`，净高 0.25 m、净宽 0.8 m。另开终端发送目标：

```zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
ros2 topic pub --once /decision/nav_goal interfaces/msg/NavGoal '{x: 5.0, y: 2.0, fixed: true}'
```

上述路径对应当前本机工作区；复制到其他位置时请使用实际路径。工作区改名或移动后，旧的
`build/`、`install/`、`log/` 中受影响的包应保留备份，再从仅加载 Humble 的环境重新
构建。CMake 缓存和安装环境包含绝对路径，不能直接沿用，也不要同时加载
`Sim_ref/rmoss2/install` 中的同名仿真包。所有节点均在本机运行时，启动和发目标的终端
均可先执行 `export ROS_LOCALHOST_ONLY=1`。

本工作区还保留原自瞄与 LFSim26，使用 `tools/build_lfsim27.sh` 仅发现完整仿真链所需
源码，避免无关工程的同名包冲突。迁入的 `sdformat_tools` 副本设有 `COLCON_IGNORE`，
共用现有 LFSim26 中的同名工具包；旧工程源码不变。详见[迁移记录](docs/MIGRATION_WS26.md)。

导航包 `nav_executor_omni` 在未指定构建类型时默认使用 Release，以满足 MPC 控制周期；
仍可显式指定 Debug 或 RelWithDebInfo。空构建类型产生的无优化版本可能导致 MPC 超时，
表现为过洞后停止、反复重规划。最近一次排查结果见 [验证记录](docs/VALIDATION.md)。

其他入口：

```zsh
# 空场景，只启动机器人与仿真接口
ros2 launch simulator bringup_sim.launch.py
# 只运行服务端，仍生成雷达数据
ros2 launch simulator hole_demo.launch.py headless:=true
# 实体洞口，不启动导航，用于手动控制与碰撞测试
ros2 launch simulator hole_demo.launch.py navigation:=false
# 桌面 2027 STL 接入的实体场景与机器人；当前不启动导航
ros2 launch simulator rmuc_2027.launch.py
# 已整合的比赛场景（仅仿真；导航需要另配与其对齐的地图）
ros2 launch simulator sim.launch.py world:="$(ros2 pkg prefix simulator)/share/simulator/resource/worlds/rmuc_2025_world.sdf"
```

GPU 雷达仍需要可用图形上下文；无显示服务器时使用 `xvfb-run -a ros2 launch ... headless:=true`。演示场景生成需要系统 ROS Python 中可导入 `msgpack`（rosdep 键 `python3-msgpack`）。

2027 场景的输入来源、坐标偏移、出生点和导航接入范围见 [RMUC2027 地图说明](docs/RMUC2027_MAP.md)。

新版四轴模型的激光定位、感知、导航与手动接管统一入口为
`ros2 launch simulator autonomy_sim.launch.py`，也可从工程根目录执行
`./start_sim.sh --integrated` 同时打开键盘控制。实际场地语义地图仍暂缓，默认自动行驶
受健康检查阻止，手动控制可用。参数和接口见 [导航软件接入说明](docs/NAVIGATION_INTEGRATION.md)。

导航、定位、感知和仿真的后续改动及验证结果统一记录在 [持续修改日志](docs/POST_ROLLBACK_CHANGELOG.md)。

## 控制与反馈

| 话题 | 类型 | 含义 |
|---|---|---|
| `/nav_executor_omni/cmd_vel` | `geometry_msgs/TwistStamped` | 底盘系 vx、vy、omega；frame 必须为 `chassis_link` |
| `/nav_executor_omni/chassis_cmd` | `interfaces/RoboCmd` | mode=3 放下、mode=4 恢复；速度仍由 TwistStamped 提供 |
| `/nav_executor_omni/hole_heading` | `geometry_msgs/QuaternionStamped` | map 系大 Yaw 目标，转换为相对底盘的关节目标 |
| `/chassis/motion` | `geometry_msgs/TwistStamped` | 物理引擎实测底盘系速度 |
| `/serial_bridge/chassis_status` | `interfaces/NavStatus` | 变形执行状态与示例电量/功率参数 |
| `/serial_bridge/joint_state` | `interfaces/JointState` | 实测大 Yaw / Roll 角；已到位形态为 3 / 4 |
| `/serial_bridge/robot_status` | `interfaces/RobotStatus` | 示例蓝方与血量反馈 |
| `/serial_bridge/comp_stage` | `interfaces/CompStage` | 默认比赛中，供导航状态机使用 |
| `/sim/odom` | `nav_msgs/Odometry` | Gazebo 真值里程计；pose 在 odom，twist 在 chassis_link |
| `/small_glim/registered_cloud` | `sensor_msgs/PointCloud2` | 仿真雷达输入；保留 lidar_link 坐标，map_server 根据 TF 转换 |

变形先发布 PREPARING_HOLE / RESTORING 并停止底盘，读取 Gazebo 关节角到位后才发布 READY。到位超时进入 FAULT，不用定时器伪造完成。命令超时、错误坐标系、过旧时间戳、非有限速度均会停车。

原占位模型入口使用真值定位：`map -> odom -> chassis_link`，`map -> imu_world`，以及 robot_state_publisher 的关节 TF。不要同时启动真实 `serial_bridge`、`tf_maintainer` 或另一套发布相同 TF 的定位节点。未启动 small_glim；沿用其点云话题是为了对接现有 map_server。小 Yaw / Pitch 已使用活动关节，并通过原有 IMU → PID → 云台执行器链路接收 `/autoaim_controller/shoot_cmd`（`interfaces/ShootCmd`）；Roll 放下期间停止这两个关节的速度控制。射击与灯条模块保留，临时模型没有炮管/灯条插件，默认关闭射击；裁判节点提供固定示例状态，不模拟完整比赛判罚。

## 场景与模型配置

- `description/config/lfsentry_omni.yaml`：底盘尺寸/质量、四轮位姿、轮径、转速上限、大 Yaw / Roll 机构、关节力矩/速度、雷达参数。正常最高 0.40 m，折叠后约 0.20 m；均为示例尺寸。
- `simulator/config/base_params.yaml`：C++ 底盘、云台 PID、变形控制与射击参数。
- `simulator/config/referee_system.yaml`：示例比赛阶段、血量和允许发弹量。
- `simulator/config/omni_drive.yaml`：等效驱动力、角速度/线速度限制和超时。
- `simulator/config/hole_demo.yaml`：地图尺寸、分辨率、洞口宽高和出生点。一次生成 SDF、msgpack、PCD，三者使用同一坐标。

全局代价和地形方向仍由 msgpack 生成；示例 PCD 只供局部点云剔除静态背景，避免已知墙体再次参与局部障碍膨胀。`map_server` 的地图文件参数现在同时接受原有相对文件名和绝对路径，演示不覆盖原地图。

OmniDrive 使用四轮雅可比和统一转速限幅，通过等效平面力/力矩驱动刚体，碰撞由 Gazebo 处理；这不是逐滚子接触的高保真全向轮模型。

## 替换实际模型

简单更换外观可配置 `body.mesh` / `body.mesh_pose`；此时碰撞仍使用 YAML 箱体。完整替换使用：

```zsh
ros2 launch simulator sim.launch.py \
  model_config:=/absolute/robot.yaml \
  model_sdf:=/absolute/robot.sdf \
  robot_urdf:=/absolute/robot.urdf
```

SDF 保留与 YAML 一致的轮关节，以及 `chassis_link`、`big_yaw_link`、`roll_link`、`lidar_link` 和 `big_yaw_joint`、`roll_joint`；不要重复加入驱动、关节状态发布器、上述关节控制器或示例 lidar / gimbal_imu 传感器。URDF 必须匹配实际几何/关节关系。修改物理尺寸时同步校准 `nav_executor_omni/config/navigation.yaml` 的正常/钻洞包络、间隙和轮参数。

当前入口面向单机器人，ROS namespace / frame_prefix 必须为空。

## 导入的桌面 URDF

`Desktop/robot/robot.urdf` 及其 10 个引用 STL 已导入 `description/urdf/robot.urdf` 和
`description/meshes/robot/`。加载工作区环境后，可独立预览模型：

```zsh
ros2 launch description robot_preview.launch.py
```

当前使用 2026-10-27 21:01 带完整质量/惯量的新导出，包含 10 个物理连杆；雷达 Link_17 固定在大 Yaw 的 Link_10 下。
大、小 Yaw、折叠 Roll 和 Pitch 均独立；四轮及两个 Yaw 为 continuous。折叠关节名已更新为 gimbal_pitch_link。
2027 场景默认加载新版模型，并已接通原生 C++ 四轮驱动、8 关节反馈、TF 和四机构轴折叠/恢复。
统一配置为 `description/config/desktop_robot.yaml`；尚未确定的标定均为 `null`，
沿用替换前限位和目标：折叠时两 Yaw 为 0、`gimbal_pitch_link=1.414`、`gimbal_link=-1.414` rad，恢复姿态为四轴零位。
`/sim/manual_cmd_vel` 的行驶许可等待四个机构轴全部实际到位并稳定；折叠/恢复指令沿用 `RoboCmd.mode=3/4`。
瞄准、导航和云台 IMU 继续禁用；雷达使用通用仿真参数启用。
仿真使用随连杆运动的凸包碰撞和轮圆柱，折叠后碰撞总高度从约 41.37 cm 降到 27.94 cm；原始 STL 保留作显示。
雷达实体、TF 和真实场景 GPU 扫描已接入，原始点云为 `/sim/points`，frame 为 `lidar_link`。
`desktop_robot.yaml` 的 `sensors.lidar` 使用通用预览参数（360×16、±0.35 rad 垂直视场、0.1～12 m、10 Hz 仿真时间），
扫描原点暂与 CAD 雷达连杆重合，尚非指定型号的实测标定。运行 `ros2 launch description robot_preview.launch.py live:=true` 可在 RViz 查看点云。
同一雷达连杆已启用 200 Hz 虚拟 IMU，输出 `/sim/imu`（`lidar_imu_link`），与雷达外参为单位变换。
独立 `ros2 launch simulator small_glim_sim.launch.py` 会配置 LIO 输入和点云清洗，
保留 Gazebo 真值 TF；详细参数、地图保存方式及剩余导航接入见[虚拟 IMU 说明](docs/VIRTUAL_IMU.md)。
四轮保留方向性摩擦，沿滚动方向抓地、沿轮轴方向低阻力。
摩擦系数在同一模型 YAML 的 `wheel_friction` 中设置，目前为仿真示例参数；接触试验、地图停车结果和旋转侧偏限制见[方向性摩擦说明](docs/DIRECTIONAL_FRICTION.md)。
启动、手动指令、独立 Yaw 反馈语义和验证结果见[四轴适配说明](docs/FOUR_AXIS_ADAPTATION.md)。
四轴语义 TF、模型检查命令、实时 RViz 查看方式及最新网格相交/缺失标定清单见[四轴模型接入](docs/FOUR_AXIS_MODEL.md)。
比赛场景及 F/R 键盘控制可由上层目录的 [`start_sim.sh`](../start_sim.sh) 一键启动，启动与退出用法见[目录说明](../README.md)。
具体结论、截图、复查命令及备份位置见[导入验证记录](docs/ROBOT_IMPORT_VALIDATION.md)。

## 验证

```zsh
# 工作区根目录
colcon test --packages-select gz_plugins
# 空场景正在运行、导航停止时：测试三轴运动、变形握手、超时及非法命令
python3 src/LF_Simulation/LFSim27/simulator/test/smoke_sentry.py
# 全新默认 hole_demo 正在运行时：发送目标，验证自主过洞与恢复
python3 src/LF_Simulation/LFSim27/simulator/test/smoke_hole.py
```

已实际验证头部关节放下/恢复、0.30 m/s 前进与横移、0.40 rad/s 旋转、命令超时停车，以及原导航规划器自主通过实体洞口后恢复并到达目标。参数和占位机构不代表实车标定结果。

RFID 可选桥接采用单机器人原生位字段，默认己方补给区 bit 19；检测器进入/离开语义参见 [Gazebo Fortress PerformerDetector](https://gazebosim.org/api/gazebo/6/classignition_1_1gazebo_1_1systems_1_1PerformerDetector.html)。它不在导航演示默认启动链中。
