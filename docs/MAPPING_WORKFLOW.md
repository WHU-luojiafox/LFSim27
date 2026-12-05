# 雷达定位、实时建图与地图保存

本流程用于当前四轴哨兵的 Gazebo 仿真。复用现有 `small_glim`、`odom_localizer`、
原生 C++ 控制及 `rosbag_recorder`；同一会话只启动一套雷达惯性里程计。
地形语义地图不参与三维点云建图。未配置语义图时仍可手动驾驶、定位、建图和保存，
自动导航继续受原有健康检查限制。

## 一键启动

```zsh
cd /home/luojiafox/lfsentry_ws26/src/LF_Simulation
./start_sim.sh --mapping
# 已构建：./start_sim.sh --mapping --no-build
```

打开 Gazebo、键盘窗口与 RViz。Gazebo 保持自由视角，RViz 也可以自由旋转、平移和缩放。
键盘 `i/,` 前后、`j/l` 转向、`Shift+J/L` 平移，`k` 或空格停车；`F/R` 折叠/恢复。
建图开始时保持静止，让 IMU 和点云初始化，然后缓慢移动并覆盖需要建图的区域。
首张累计地图需要等待约 3 秒仿真时间的平滑窗口，再等待一个关键帧处理周期。

```zsh
# 在另一终端执行；自动加载本工作区环境
./start_sim.sh --save-map       # 生成检查点并导出，扫描继续
./start_sim.sh --finish-map     # 停车、等待平滑窗口排空、结束本轮建图，定位继续
./start_sim.sh --stop           # 保存本轮地图后关闭会话，并等待录包完成
```

关闭 Gazebo、键盘窗口或在启动终端按 Ctrl+C，也会执行保存和等待退出。
单独关闭 RViz 只关闭显示。保存失败会显示具体原因和日志位置，原始检查点仍可查阅。
直接使用下方 ROS launch 时，建议先调用 `mapping_control finish` 再结束 launch；
launch 自身退出仍会保存原始 LIO 地图，但场地坐标导出需要 ROS 和定位节点仍在运行。

## 统一配置

`simulator/config/autonomy.yaml` 的 `mapping` 段控制自动启用、输出根目录、发布周期、
自动保存周期、体素降采样、RViz、录包话题及退出等待。物理传感器参数继续读取
`description/config/desktop_robot.yaml`。默认 `mapping.enabled: false`，原 `./start_sim.sh`
手动入口和 `--integrated` 入口保持原有用途；`--mapping` 显式启用本流程。

```zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 launch simulator autonomy_sim.launch.py headless:=true mapping:=true
# 后台验证时可加 rviz:=false；record:=false 可关闭录包
# output_root:=/absolute/directory 覆盖本次输出根目录
```

建图需要 `localization:=lio`；`truth` 模式与建图同时选择会报错，避免把仿真真值当作雷达建图。
保持现有先验 PCD 时，定位节点持续提供 `map -> slam_odom`。`prior_cloud:=none` 可只建原始
LIO 地图；没有有效全局配准时不会导出声称位于场地坐标系的地图。

## 数据和坐标

```text
雷达/IMU -> small_glim -> slam_odom 下完整累计点云
                    -> localization_body -> slam_odom 下底盘轨迹
先验 PCD + 实测点云 -> odom_localizer -> map <- slam_odom
原始地图检查点 + 有效配准变换 -> map 坐标地图
```

| 话题/服务 | 类型 | 用途 |
|---|---|---|
| `/small_glim/global_map` | PointCloud2 | 完整累计地图，`slam_odom`，可靠且保留最新一份供后加入的 RViz 使用 |
| `/small_glim/registered_cloud` | PointCloud2 | 当前配准扫描 |
| `/small_glim/ivox_cloud` | PointCloud2 | 局部匹配子图 |
| `/mapping/body_path` | nav_msgs/Path | 使用实测关节 TF 换算后的底盘轨迹，`slam_odom` |
| `/small_glim/mapping_status` | String JSON | 关键帧、点数、检查点、排队和保存错误 |
| `/mapping/status` | String JSON | 场地坐标导出结果和会话目录 |
| `/mapping/save` | std_srvs/Trigger | 保存并尝试场地坐标导出，返回实际文件路径 |
| `/mapping/finish` | std_srvs/Trigger | 结束本轮建图并导出；直接调用前应停车并等待平滑窗口排空 |
| `/small_glim/set_mapping` | std_srvs/SetBool | `true` 启动新一轮，`false` 结束并等待原始地图保存 |
| `/small_glim/save_map` | std_srvs/Trigger | 只保存原始 LIO 地图的底层接口 |

`ros2 run simulator mapping_control save/finish` 是带完成确认的命令行入口；`finish` 会持续发送
零速度并等待配置中的 `finish_drain_seconds` 仿真时间。暂停状态应先恢复仿真，再排空与保存。
完成一轮后可以重开一轮：

```zsh
ros2 service call /small_glim/set_mapping std_srvs/srv/SetBool '{data: true}'
```

新轮次使用独立目录，旧地图不覆盖。传感器里程计和底盘定位在结束/重开建图时保持运行。

默认输出在 `~/mapping/session_<时间>/`：

```text
session.json                     # 输入配置、URDF/先验点云校验和与坐标说明
integration.yaml / model.yaml / scene.yaml / urdf.urdf
body_trajectory.csv              # stamp_s,x,y,z,qx,qy,qz,qw；slam_odom 下底盘轨迹
bag/                             # MCAP、metadata.yaml
latest_map.json                  # 最新成功导出的场地坐标地图
maps/mapping_<时间>/
  frame_*.pcd / poses.txt         # 原有离线优化器可读取的原始关键帧格式
  checkpoints/mapping_N.pcd       # 不可变检查点，binary XYZ
  checkpoints/mapping_N.pcd.json  # frame_id、stamp、点数、关键帧数、版本
  mapping.pcd / mapping.json      # 最新原始 LIO 地图入口
  mapping_N_map.pcd[.json]        # 冻结一次有效刚体变换后的场地坐标版本
  mapping_map.pcd / mapping_map.json
```

PCD 原子写入后才确认保存成功。后台自动保存默认为 30 秒墙钟时间，只有新增关键帧时才生成
新版本；各次保存保留历史检查点。`frame_*.pcd` 使用各关键帧的 IMU 局部坐标，
`poses.txt` 保存对应的 `T_slam_odom_imu`；合并的 `mapping.pcd` 使用 `slam_odom` 坐标。
原始数据不改写。
场地坐标导出要求全局配准有效、输入新鲜、TF 可在当前仿真时刻查询；元数据记录实际使用的
`T_target_source` 和文件 SHA-256。它是统一的刚体配准，不是在线回环或全局漂移优化。

地图已经覆盖需要定位的区域后，可停车结束并使用导出地图重新启动定位：

```zsh
ros2 launch simulator autonomy_sim.launch.py \
  prior_cloud:=/absolute/path/to/mapping_map.pcd
```

该版本仍在原场地 `map` 坐标下，可沿用对应出生位姿。`mapping.pcd` 位于 `slam_odom`，
重用前必须读取元数据并做坐标配准。输入地图不会自动替换，新的语义图也不会从扫描自动生成。

## 录包与验证

沿用独立 `rosbag_recorder`，仿真模式自动录制而不依赖裁判比赛阶段。
包含 `/clock`、原始雷达/IMU、预处理点云、TF、机器人描述、原始及接口关节反馈、
底盘和传感器里程计、累计地图、轨迹、定位及建图状态。录制时间使用仿真时钟；
`/tf_static` 与机器人描述使用持久化 QoS，退出时等待 MCAP 元数据写完。

在已启动的同一 ROS 域中执行集成验证：

```zsh
python3 LFSim27/simulator/test/smoke_mapping.py --output /tmp/mapping_smoke.json
```

验证移动中存图、持续里程计、原始和场地地图坐标一致、自动检查点、结束后定位继续、
新一轮目录隔离以及后加入订阅者收到完整地图。此脚本会短距离移动机器人，需使用空旷出生区域。
全场精度、在线回环、任意位置重定位属于后续独立验收项目。
