# 新版四轴机器人的导航软件接入

适用工程：`/home/luojiafox/lfsentry_ws26/src/LF_Simulation`，ROS 2 Humble / Gazebo Fortress。
已接入仿真的配置、接口、启动链路和用户标注的 RMUC2027 语义地图。

2026-10-30 已补充 `--mapping` 实时建图、全图/轨迹显示、检查点保存、场地坐标导出与
仿真 MCAP 录包。操作见 [建图与地图保存](MAPPING_WORKFLOW.md)，物理配置与 TF 职责沿用本文。

2026-11-13 按用户选择，将导航执行和过洞逻辑移植为
[WHU-luojiafox/LFSentryNav27 的 78dff99 版本](https://github.com/WHU-luojiafox/LFSentryNav27/tree/78dff996f7be35738c7d9948063f64506ba339c7)。
保留现有雷达建图、定位、感知状态接口、仿真时钟和反馈采样适配，以及从实际模型推导参数的接入。
公共仓库 `a5ff709` 的消息定义与本工程一致，无需替换消息；本地额外服务和录包支持保留。
11-13 回退时恢复过实测大 Yaw 跟随，并移除 `lock_big_yaw_when_folded`。
11-15 已按用户授权调整为实测洞轴导向：准备、折叠直通、MPC 后备和回退共享同一轴；
折叠大 Yaw 仍保持相对零位。完整版本差异见 [回退后修改记录](POST_ROLLBACK_CHANGELOG.md)。
2026-11-14 单独补回坡面邻接洞口的包络一致性修复：规划层与过洞区域计算共用完整车体覆盖范围，
在需要折叠的位置使用折叠包络和洞口方向。11-15 的固定洞轴适配在该包络修复上继续保留完整扫掠检查。
迁移范围和验证记录见 [NAVIGATION_ROLLBACK.md](NAVIGATION_ROLLBACK.md)。

## 启动与控制

```zsh
cd /home/luojiafox/lfsentry_ws26/src/LF_Simulation
./start_sim.sh --integrated
```

已构建时加 `--no-build`。原来的 `./start_sim.sh` 继续用于模型与手动运动。
集成模式启动时保持手动；键盘窗口 `A` 选择自动，`M` 选择手动，运动、停车和 `F/R`
按键立即接管为手动。`F` 折叠、`R` 恢复，动作中底盘停车；恢复四轴实际回零并稳定后
才放行运动。Gazebo 使用自由视角。

只启动后端及全部算法节点：

```zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 launch simulator autonomy_sim.launch.py headless:=true
```

GPU 雷达需要图形上下文。已有桌面会话可直接运行，无显示服务器时使用 `xvfb-run -a`。
不要叠加启动第二组相同的仿真、TF 或定位节点。

## 配置与数据流

统一集成配置是 `simulator/config/autonomy.yaml`。模型尺寸、轮速上限、关节映射和限位
继续读取 `description/config/desktop_robot.yaml`；没有另写一组机器人几何参数。

到点参数也从该入口读取：`navigation.goal_tolerance: 0.15` 米，
`navigation.goal_deadzone: 0.08` 米。保持死区必须小于到点容差，顺序路点程序
使用同一到点容差，并在实测速度降下来后才发下一目标。
导航的控制历史、反馈超时和路线进度在 `use_sim_time=true` 时随 `/clock` 计时，
避免低实时率仿真被误判为控制断流；实车继续使用单调时钟。
Gazebo 的 50 Hz 运动反馈按仿真时间采样为 MPC 所需的 20 Hz，控制仍由反馈驱动。

```text
Gazebo 雷达/IMU → /sim/points、/sim/imu
  → 点云格式整理、按实测关节 TF 去除机器人自身 → small_glim
      ├─ 传感器里程计 → localization_body → 底盘定位和 TF
      ├─ registered_cloud / ivox_cloud → odom_localizer → 先验地图配准
      └─ registered_cloud + 实际采样时刻 TF → map_server → 局部障碍和预测代价图
map_server 的语义地图 → 原有 nav_executor_omni → 原生 C++ CommandMux
键盘速度、F/R、A/M ────────────────────────────┘
  → ChassisController / ImportedPoseController → gz_module → Gazebo
```

TF 的唯一发布职责：`odom_localizer` 发布 `map → slam_odom`，`localization_body`
发布 `slam_odom → chassis_link`，`robot_state_publisher` 发布实际关节与雷达外参。
LIO 模式关闭原真值定位 TF 和 small_glim 自带 TF，避免多方发布同一个子坐标系。
`map → imu_world` 是保持 Z 轴竖直的恒等参考，用于局部点云 ROI。

雷达和虚拟 IMU 同装在大 Yaw 上。`localization_body` 使用采样时刻的
`chassis_link → lidar_imu_link` 实测关节变换，从传感器位姿反算底盘位姿；包含旋转
和安装偏移，避免把大 Yaw 自转当成底盘运动。实际场地配准初值来自配置的出生位姿，
持续校正依赖雷达点云与先验 PCD 的匹配。`localization:=truth` 仅供仿真调试和隔离测试。

导航矩形包络约 `0.594 × 0.594 m`，恢复高度约 `0.414 m`、折叠高度约 `0.23955 m`，
由当前实际碰撞几何计算。平移合速度不超过模型的 `0.3 m/s`，角速度不超过 `0.5 rad/s`。
原有关节限位和折叠目标保持不变，折叠后其他轴保持零位，物理碰撞随关节一起运动。
过洞统一配置位于 `autonomy.yaml` 的 `navigation.hole`。`enabled: true`、`height: 0.25`
和 `navigation.clearance: 0.005` 已通过当前模型净空检查；`enabled: false` 时禁用 HOLE 路由。
折叠目标为 `fold=2.1`、`pitch=-1.414 rad`。逐洞位置、方向及净宽/净高在 `hole.tunnels` 配置。
西侧洞口 `west_low_passage` 已按实体 STL 接入：中心 `(9.314477, 2.764312)`、
方向 `-π/2`、有效长度 `0.360 m`、实际净宽 `0.800 m`、净高 `0.250 m`。
该洞两侧实体墙已从误标的 HOLE 中恢复，5 cm 栅格内保守保留 75 cm 通行标注。
修正后的普通出生点长路线已完成规划、洞外折叠和实际进入，出洞横向偏移触发扫掠保护，
仍保持折叠停车；该路线的恢复和到点尚未通过，详见 `validation/hole_width_fix_20261114_152848/`。
独立过洞速度由 `hole.max_speed` 等参数配置，
启动时统一下发，不再被普通地形速度覆盖。斜坡通行仍默认禁用。

`./start_sim.sh --hole` 会在真实比赛地图的指定洞前出生，等待雷达定位和反馈稳定后发送
一次导航目标，由原有状态机停车对齐、折叠、穿洞、整车出洞停车恢复。
`/sim/hole_demo_status` 提供演示阶段、实际位置和形态反馈事件；手动接管后演示不会自动重启。
该模式和普通 `--integrated` 共用启动链路、控制仲裁及健康检查，不调用独立的小场景 `hole_demo.launch.py`。
规划层复用 `make_omni_traversal_map()` 的整车 HOLE 包络，避免最近地形为斜坡时误用正常车高封闭入口。
完整足迹、真实障碍及净高检查继续生效。几何回归通过不等同于所有比赛路线均已通过运动验证。

## 接口

| 话题 | 类型 | 用途 |
|---|---|---|
| `/sim/points`、`/sim/imu` | PointCloud2、Imu | Gazebo 原始扫描和虚拟 IMU |
| `/sim/slam_points` | PointCloud2 | 有限点、保留 ring、仿真整帧采样的零点时差 |
| `/localization/odometry` | Odometry | `slam_odom` 系底盘位姿与估计速度 |
| `/small_glim/registered_cloud`、`/small_glim/ivox_cloud` | PointCloud2 | LIO 已配准扫描与局部子图，坐标系 `slam_odom` |
| `/map_server/obstacle_points` | PointCloud2 | `map` 系局部新增障碍点云，可用于 RViz |
| `/map_server/local_cost_map` | OccupancyGrid | 标准 0–100 代价显示，可用于 RViz |
| `/map_server/local_cost_maps` | interfaces/CostMaps | 保留导航原有 0–255 代价及动态预测接口 |
| `/decision/nav_goal` | interfaces/NavGoal | 导航目标，`x/y` 为 map 系米，`fixed` 为到点保持 |
| `/nav_executor_omni/cmd_vel` | TwistStamped | 自动底盘系速度 |
| `/nav_executor_omni/chassis_cmd` | interfaces/RoboCmd | 自动折叠/恢复，mode 3/4 |
| `/nav_executor_omni/hole_heading` | QuaternionStamped | map 系大 Yaw 目标，仅自动且健康时生效 |
| `/sim/manual_cmd_vel` | TwistStamped | 手动底盘系速度，frame 为 `chassis_link` |
| `/sim/manual_chassis_cmd` | interfaces/RoboCmd | 集成模式手动 F/R |
| `/sim/control_mode` | String | `manual` / `auto` |
| `/sim/selected_cmd_vel`、`/sim/selected_chassis_cmd` | TwistStamped、RoboCmd | 仲裁后的原生控制输入 |
| `/serial_bridge/joint_state`、`/serial_bridge/chassis_status` | interfaces/JointState、NavStatus | 实测关节、折叠完成及底盘反馈，保留原有协议 |
| `/sim/integration_status`、`/sim/control_status` | String，内容为 JSON | 总体就绪状态及当前控制来源 |
| `/sim/drive_status` | String，内容为 JSON | IMU 判坡、驱动力、轮体速度差和驱动保护 |
| `/localization/status`、`/odom_localizer/status`、`/map_server/status` | String，内容为 JSON | 位姿、全局配准及感知的健康状态 |

健康检查要求：位姿、关节、底盘反馈、局部感知和全局配准持续有效，且真正加载语义地图。
当前四轴模型启用 IMU 坡面辅助时，还要求 `/sim/drive_status` 持续有效且驱动就绪。
过期、未来时间戳、非法帧或非有限速度不进入运动控制。自动模式下断流会停车并退回手动，
数据恢复后需要重新按 `A`，不会自行恢复旧的行驶命令。折叠到位仍保持大 Yaw 零位。

## IMU 坡面辅助

手动和自动速度共用原生 C++ 驱动的坡度重力补偿，配置入口为
`simulator/config/omni_drive.yaml` 的 `slope_assist`。安装倾角与大 Yaw 转动被扣除后再判坡，
保留原速度上限、合力限幅、指令超时与电源门控。堵转或轮体速度持续不一致会保护停车。
Foxglove 可通过 `/sim/drive_status` 查看倾角、补偿力、最终合力与保护原因，
具体参数、复位方法及物理回归见 [SLOPE_ASSIST.md](SLOPE_ASSIST.md)。
标准 20° 坡道通过，但实际场地约 `(5.81, 8.02)` 的坡顶接触仍在 150 N 合力下受阻；
正式配置保留斜坡路由禁用，等待碰撞几何及通行姿态检查，不将软件助力接入视为全场通行验证。

## 语义地图

当前 `semantic_map` 指向 `package://simulator/resource/maps/RMUC2027_V1.0.0.msgpack`，
使用已标注的地形和通行方向；2026-11-01 补充了依据场地实体校核的斜坡区域。
地图为 600 × 360 像素，分辨率 0.05 m。若清空该路径，健康状态给出
`semantic_map_missing`，自动导航不会放行。

更换地图时，在 `autonomy.yaml` 的 `semantic_map` 填入与世界/PCD 对齐的实际 `.msgpack` 路径。
文件需要 `width`、`height`、`resolution`、`terrain`、`direction`，其中最后两项是字节串。
修改洞高、洞宽和过洞速度使用 `navigation.hole`；坡道开关仍为 `navigation.enable_slopes`。
旧 `navigation.passage_height` 仅作兼容输入，与新配置同时存在且高度冲突时启动报错。
原有实体 PCD 已接入全局配准和静态点云比对，它不能代替地形和通行方向语义。

地图和定位健康后，在键盘窗口按 `A`，再发送目标，例如：

```zsh
ros2 topic pub --once /decision/nav_goal interfaces/msg/NavGoal \
  '{x: 2.5, y: 1.5, fixed: true}'
```

此坐标仅演示接口格式，实际目标必须依据已加载地图选择。
早期闭环记录使用隔离的合成场地；当前已接入实际比赛场地标注。
实车零位、安全角度、轮速标定等仍保留原来的未知配置。

## 本机验证记录（2026-10-28）

| 项目 | 结果 |
|---|---|
| 原始构建入口与增量重建 | `./tools/build_lfsim27.sh`，19 个包通过 |
| 点云格式、机体去除、动态外参和几何配置 | 6 项 Python 测试通过 |
| 全向轮运动学 | 3 项 C++ 测试通过 |
| 原独立手动启动链 | 原 `smoke_imported.py` 通过，移动、编码器、限位、折叠恢复及传感器回归正常 |
| 无语义地图 | 定位、感知和反馈就绪，自动运动被阻止；手动移动和 F/R 正常 |
| 测试地图导航 | 真值定位目标误差约 9.1 cm，激光定位目标误差约 7.5 cm，均到点停车 |
| 实测雷达随大 Yaw 自转 | 0.4 rad 目标到位，底盘估计位移约 1.1 mm，物理底盘未移动 |
| 动态障碍感知 | 移动物理障碍后输出 map 系障碍点云，局部代价为 100 |
| 控制接管与断流 | 手动立即接管；定位、感知、监控断流时自动停车，恢复后需重新选择自动 |
| 自动折叠接口 | 持续收到朝向目标时，折叠后大 Yaw 仍保持零位；恢复全轴回零后放行 |
| 实际场地一键入口 | Gazebo 和键盘窗口启动成功，无重复数据源；仅缺语义地图，未发布伪全局地图 |

修复了静止重复配准的数值停滞误判，继续执行误差、重叠率、信息矩阵和跳变检查。
局部子图配准被拒绝时，会用有时间戳检查的近期扫描窗口重试，质量和跳变门限保持原值。
定位、感知与 LIO 包默认使用 Release，避免普通构建无优化导致积压；显式 Debug 等选择保留。
原始资料与修改前文件已归档并校验 SHA-256。

完整日志、测试数据和修改清单：
`/home/luojiafox/lfsentry_ws26/validation/navigation_integration_20261028_203753/`。
修改前备份：
`/home/luojiafox/lfsentry_ws26/backups/before_navigation_integration_20261028_203753/`。
