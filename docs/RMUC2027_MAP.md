# RMUC 2027 点云与 STL 场景接入

机器人已于 2026-10-25 切换为新增独立大 Yaw 的四轴 URDF，当前基础驱动和反馈接入状态见[四轴适配说明](FOUR_AXIS_ADAPTATION.md)。本文末尾的运动、雷达和 READY 结果保留为 10 月 19 日旧占位模型的历史验证，不能用于描述新版未知标定的功能。

桌面已有配套 STL，因此本次直接使用 STL 生成 Gazebo SDF 的静态显示和碰撞模型，保留原 PCD 作为后续地图处理输入，没有重新从点云重建三角面。桌面原文件保持不变。

## 文件

| 文件 | 用途 |
|---|---|
| `simulator/resource/models/rmuc_2027/model.sdf` | 静态地图模型，包含 visual 和 collision |
| `simulator/resource/models/rmuc_2027/meshes/rmuc_2027.stl` | 原 STL 的逐字节副本 |
| `simulator/resource/models/rmuc_2027/source_manifest.json` | 输入校验和、配准结果、实际采用的变换和范围 |
| `simulator/resource/worlds/rmuc_2027_world.sdf` | 可直接加载的世界，包含物理、传感器和 GUI 配置 |
| `simulator/resource/maps/RMUC2027_V1.0.0.pcd` | 原 PCD 的逐字节副本 |
| `simulator/config/rmuc_2027.yaml` | 场景选择和机器人出生位置的配置入口 |

输入 PCD 有 1,000,000 个点，STL 有 378,666 个三角面；按米制 1:1 接入，平面范围约 28 × 16 m。

## 坐标关系

输入 STL 和 PCD 的原点存在偏差。通过网格采样、点到面配准和直接点到三角面距离检查，得到 STL 到 PCD 坐标系的近似平移：

```text
x = -0.148173 m
y = -0.063733 m
z = -0.019449 m
```

该平移仅写入地图模型的 `<pose>`，STL 和 PCD 数据不改写。拟合得到的旋转小于微弧度量级，本次忽略，以保持原始 z-up 轴向。

对 20,000 个抽样 PCD 点检查，对齐后的中位点面距离约 0.028 mm，95 分位约 0.772 mm；约 3.9% 的样本仍距 STL 超过 5 cm。两份输入有部分表面不一致，不能视为全点完全重合。完整结果在 `source_manifest.json` 中。

输入本身包含约 ±1.5° 的大面积倾斜表面，本次保留其几何。场景另设 z=-0.05 m 的兜底平面；机器人出生区域的网格表面约在 z=0.14 m。

## 构建与启动

```zsh
cd /home/luojiafox/lfsentry_ws26
./tools/build_lfsim27.sh
source install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 launch simulator rmuc_2027.launch.py
# 仅服务端：追加 headless:=true
```

默认从 `(1.875, 1.875, 0.29)` 生成新版机器人，可在 `simulator/config/rmuc_2027.yaml` 修改。模型配置为 `description/config/desktop_robot.yaml`，沿用原 bringup 的 C++ 控制和反馈分层；未知标定下仅启用手动底盘与启动姿态保持，导航、折叠、瞄准及传感器保持禁用。

## 使用范围

本次接入的是物理仿真场景。2027 场地尚未制作配套的地形/方向 msgpack，因此此入口没有启动 `map_server` 和 `nav_executor_omni`。PCD 不会自动替代全局导航地形图；后续还需标注障碍、坡道、洞口和通行方向，并核对 PCD/STL 中不一致的表面。

当前底盘使用等效平面力和速度比例控制，在上述倾斜表面上零速度指令仍可能留下坡向漂移。短时运动和碰撞检查不能替代坡面上的长时间位置保持与全场自主导航验证。演示查看时可暂停 Gazebo，后续需结合位置闭环和真实参数校准处理坡面保持。

模型和世界文件通过 `ign sdf -k` 检查，更新后 19 个包构建通过。短时运行检查中，机器人行进约 0.419 m，0.20 m/s 前进指令的实测前向速度约 0.2007 m/s；停止前进后仍有约 -0.0300 m/s 的坡向横移，符合上述坡面保持限制。最终机器人基座 z 约 0.1366 m，高于 -0.05 m 兜底平面，确认接触的是地图网格。雷达每帧 5760 点，机构状态 READY=4。测试后已通过世界控制服务暂停 Gazebo。

本次构建、运行、配准和俯视高度图记录保存在工作区 `validation/rmuc2027_import_20261019/`。接入前源码快照及桌面输入的 SHA-256 记录保存在 `backups/rmuc2027_import_20261019_213252/`。
