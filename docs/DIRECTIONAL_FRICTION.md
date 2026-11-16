# 导入机器人全向轮的方向性摩擦

2026-10-26：四个轮子的圆柱碰撞体已加入方向性摩擦。配置入口仍为
[`description/config/desktop_robot.yaml`](../description/config/desktop_robot.yaml)：

```yaml
wheel_friction:
  rolling: 0.8
  lateral: 0.02
```

这两个无量纲数是仿真示例参数，不是实测轮胎参数。原有 `calibration` 中的实车标定仍全部为 `null`。

## 方向及适用范围

- `lateral`：沿轮轴方向的接触摩擦，近似全向轮被动小滚子的低阻力。
- `rolling`：沿轮子滚动方向发生相对滑移时的接触摩擦，提供抓地力。它不是滚动阻力系数。

生成的 SDF 对轮子设置 `mu=0.02`、`mu2=0.8`。`fdir1` 从 URDF 关节轴换算到碰撞体坐标系，
指向低摩擦的轮轴方向；当前四轮均为局部 `0 0 1`，经轮子姿态变换后在底盘平面内。
它跟随轮轴，不会因轮子自转而变成径向或竖直方向。第二摩擦方向由接触法线和第一方向确定。

配置校验拒绝负值、非有限值、缺失或多余字段，以及 `rolling < lateral`。方向性摩擦要求
轮子的圆柱碰撞轴与关节轴对齐，避免形状和接触方向不一致。未配置 `wheel_friction` 的历史
导入配置保持零摩擦；原占位模型的生成与驱动配置没有修改。其他导入连杆仍沿用原有摩擦设置。

本机 Gazebo Fortress 使用 DART 6.12.1 / ignition-physics 5.4.0。其
[SDF 接触参数读取实现](https://github.com/gazebosim/gz-physics/blob/ign-physics5/dartsim/src/SDFFeatures.cc)
支持 `mu`、`mu2` 和 `fdir1`；同时通过下面的实际物理测试确认，而非只检查 XML 字段。

当前仍使用原 `OmniDrive`：同时给轮关节速度指令和给车身等效平面力/力矩。
本次增加了真实接触摩擦，但没有改成纯轮电机力矩驱动，也没有建立独立小滚子关节。

## 实测

独立接触试验不加载 `OmniDrive`。从当前生成的模型复制轮子碰撞体、惯量和摩擦参数，
用两个移动关节限制轮子转动，同时允许沿坡面及接触法线平移，使接触仍承担重量。
在 0.1 rad 坡面运行 4 秒：

| 接触滑移方向 | 位移 | 最终速度 |
|---|---:|---:|
| 沿轮轴，低摩擦 | 6.26944 m | 3.13392 m/s |
| 沿滚动方向，高摩擦 | 0.000205 m | 约 0 m/s |

两个方向表现不同，确认方向性摩擦由物理引擎实际执行。

整机沿用原生 C++ 控制链测试：

| 项目 | 结果 |
|---|---|
| 平地前进 / 横移，指令 0.2 m/s | 均约 0.20000 m/s |
| 平地旋转，指令 0.3 rad/s | 约 0.30000 rad/s |
| 原 2027 地图前进 / 横移 | 约 0.19990 / 0.20000 m/s |
| 地图前进时四轮实际关节速度 | 约 -2.174 / +2.174 / +2.174 / -2.174 rad/s |
| 地图出生点无指令 | 稳定后速度约 0.0000024 m/s，3 秒观测位移为零；原零摩擦约 0.051 m/s 下滑 |
| 停车 | 四轮停止，地图测试各次停车速度小于 0.002 m/s |
| 原有反馈与许可 | 8 关节、TF、启动姿态保持、非法/过期指令拒绝、超时停车、断电停车均通过 |
| 标定与功能范围 | 标定仍未知，导航、折叠、瞄准和未标定传感器仍禁用 |
| 工作区构建 | 原构建脚本完整及增量构建，均为 19 包成功 |

旋转时仍观测到约 0.0161 m/s 的侧向速度，因此不能把当前圆柱接触近似当作无侧偏的高保真全向轮。
本次只验证了上述位置和低速指令，未确认整个地图、任意坡度或实车轮地参数。

## 启动与复查

重启仿真后参数才会进入新生成的模型，原启动入口不变：

```zsh
cd /home/luojiafox/lfsentry_ws26
source /opt/ros/humble/setup.zsh
./tools/build_lfsim27.sh
source install/setup.zsh
ROS_LOCALHOST_ONLY=1 ros2 launch simulator rmuc_2027.launch.py
```

独立接触试验使用隔离的 Gazebo Transport 分区，不会向现有机器人发指令：

```zsh
python3 src/LF_Simulation/LFSim27/simulator/test/check_directional_friction.py \
  --output-dir /tmp/lfsim_friction_check
```

该试验的通过阈值针对上述默认摩擦系数及坡度；修改系数后应重新判断合理结果。

修改前备份（159 个源码/配置文件已逐项验证）：
`/home/luojiafox/lfsentry_ws26/backups/before_directional_friction_20261026_190408/`。
验证记录：`/home/luojiafox/lfsentry_ws26/validation/directional_friction_20261026_190408/`，包含
`static_checks.json`、`directional_result.json`、`flat_result.json`、`map_result.json`、原始关节测量、
生成的 SDF、诊断脚本及构建日志。
