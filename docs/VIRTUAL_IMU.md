# 雷达虚拟 IMU 与 small_glim 仿真输入

2026-10-28：`description/config/desktop_robot.yaml` 新增 `sensors.lidar_imu`。
传感器直接挂在已有物理连杆 `Link_17`，不增加质量、碰撞或机械关节。
`Link_17` 固定于大 Yaw 的 `Link_10`；雷达与 IMU 同位置、同方向，随大 Yaw 转动。
运行时 URDF 为 `Link_17` 增加两个零位姿子坐标系：`lidar_link` 和 `lidar_imu_link`。

| 项目 | 配置 |
|---|---|
| Gazebo 传感器 | `Link_17` 下的 `lidar_imu`，type=`imu`，局部 pose 全零 |
| Gazebo 话题 | `/model/lfsentry_omni/lidar_imu` |
| ROS 话题 | `/sim/imu`，`sensor_msgs/Imu`，GZ_TO_ROS |
| ROS frame | `lidar_imu_link` |
| 更新频率 | 200 Hz，按仿真时间；实际刷新速度受 real-time factor 影响 |
| 单位 | 加速度 m/s²，角速度 rad/s |
| 姿态参考 | 世界 ENU，与当前世界轴向对应，避免默认“相对启动姿态”四元数 |
| 雷达—IMU 外参 | 单位变换，`[0, 0, 0, 0, 0, 0, 1]`（xyz、xyzw） |

数据由 Gazebo 物理引擎计算。当前为理想传感器，没有注入指定实物的噪声、偏置与温漂；
这组零外参是同位置仿真假设，不替代实车标定。`calibration.gimbal_imu` 仍保持未知，
云台瞄准继续使用原有禁用状态；新的雷达 IMU 不作为云台姿态控制反馈。
`/sim/model_status` 的 `lidar_imu_enabled` 表示模型启用配置，`gimbal_imu_enabled` 仍为 false。

接入检查还发现 CAD 雷达外壳是不透明网格，未单独建模透光窗口，稳定加载后会遮挡自身扫描。
`sensors.lidar.ignore_housing=true` 仅让雷达射线忽略 `Link_17` 的外壳显示网格，
保留它在 GUI 中的显示及全部碰撞；其余机器人连杆和场地仍能遮挡射线。
这是光学窗口的仿真简化，不改动原网格或物理碰撞。

姿态参考的处理依据 [Fortress IMU 系统实现](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/imu/Imu.cc)。

## 默认启动与检查

```zsh
cd /home/luojiafox/lfsentry_ws26/src/LF_Simulation
./start_sim.sh
# 其他终端，加载同一工作区环境且 ROS_LOCALHOST_ONLY=1
ros2 topic echo /sim/imu --once
ros2 topic hz /sim/imu
ros2 run tf2_ros tf2_echo lidar_link lidar_imu_link
```

原生 `rmuc_2027.launch.py` 和选择该模型的空场景入口也会自动生成、桥接 IMU。
仿真静止时，角速度接近零，加速度模长约为重力大小；由于雷达安装有倾角，
重力通常分布在多个 IMU 轴上，不能只看加速度 z 分量。

## 独立 small_glim 仿真入口

在仿真已经启动的前提下：

```zsh
ros2 launch simulator small_glim_sim.launch.py
# 开启地图累积和正常退出时保存 PCD，输出目录可改
ros2 launch simulator small_glim_sim.launch.py mapping:=true output_root:=/tmp/sim_mapping
```

该入口读取同一模型配置，要求雷达与 IMU 在同一物理连杆原点。
加载原有 `small_glim` 算法参数后，仅覆盖仿真输入配置，保留原 Demo/实车配置文件：

- `/sim/imu` -> IMU 输入，`acc_scale=1.0`，frame=`lidar_imu_link`。
- `/sim/points` -> `lidar_for_slam` -> `/sim/slam_points`：去除非有限点、移除行填充、
  展平成 height=1，保留 xyz/intensity/ring 和原始时间戳；增加全零逐点 time。
  原始点云话题保持原格式，供 RViz 和其他消费者使用。
- 雷达是瞬时整帧采样，设置 `global_shutter_lidar=true`、`ring_field=ring`、零外参和仿真时间。
- `small_glim` 输出里程计及配准点云的 frame 为独立 `slam_odom`。
  `node.enable_tf_publish=false`，保留原 Gazebo 真值 TF 与 robot_state_publisher 的关节 TF。
  SLAM 输出尚未与场地 `map` 坐标系对齐，不可直接作为已完成定位接入的导航输入。

这里配置的是传感器及 LIO 仿真输入。2027 语义地图、导航速度入口、地图服务器的水平参考系，
以及 SLAM 输出到机器人底盘/场地图的定位接入仍属于后续导航工作。

## 验证记录

在隔离世界验证了 200 Hz IMU、静止重力约 9.8 m/s²、姿态与实际 TF 一致，以及雷达—IMU 零外参。
底盘以 0.25 rad/s 转动时，IMU 转换到世界系的角速度约为 0.2500 rad/s；
大 Yaw 单独正/反转时，分别测得约 +0.3999 / -0.3999 rad/s，保持角度后读数回零。
实际移动、折叠、恢复和停车保护回归通过，模型质量、惯量、限位和碰撞几何保持原值。

独立 small_glim 测试持续输出里程计及配准点云：短距离行驶中，LIO 位移约 0.2990 m，
物理引擎真值约 0.2965 m；正常退出成功保存含 4,443 个点的 `mapping.pcd`。
这只验证短程传感器/LIO 接入，不表示全场 SLAM 精度、回环或自主导航已经验证。

证据目录：`/home/luojiafox/lfsentry_ws26/validation/virtual_imu_20261028_193952/`。
改动前 12 个文件的独立校验备份：
`/home/luojiafox/lfsentry_ws26/backups/before_virtual_imu_20261028_193952/`。
