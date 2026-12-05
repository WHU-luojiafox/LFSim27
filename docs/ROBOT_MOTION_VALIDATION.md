# 新版机器人运动可行性检查

本文记录旧三轴 URDF 基础适配前的检查。当前模型已新增独立大 Yaw，最新接入状态见[四轴适配说明](FOUR_AXIS_ADAPTATION.md)。机构几何和限位已改变，本文的具体干涉角度不直接用于当前四轴模型。

日期：2026-10-25。对象：当前 `description/urdf/robot.urdf`，8 个连杆、4 个连续轮关节和 3 个机构关节。

结论：四轮几何具备三轴全向运动能力；使用临时关节映射、简化碰撞和项目原有 OmniDrive 后，平地前进、横移、旋转、超时停车及三个机构关节的小角度动作通过测试。2027 场地的坡面位置保持未通过；原始网格在部分机构大角度姿态下相交，不能认为 URDF 中的全行程均可用。默认哨兵启动链尚未接通新版模型。

## 测试范围

本次没有修改项目的 URDF、STL、控制器源码或默认启动配置。临时测试文件与原始反馈位于：

```text
/home/luojiafox/lfsentry_ws26/validation/new_robot_motion_check_20261025_160011/
```

动态测试保留新模型的质量、惯量和关节变换，使用轮子圆柱与其他连杆箱体作为碰撞体。沿用现有模拟器的等效驱动方式：接触摩擦 `mu=mu2=0`，`OmniDrive` 根据底盘速度误差施加平面力和力矩，同时驱动轮关节。其实现见 [`OmniDrive.cc`](../gazebo/gz_plugins/plugins/omni_drive/OmniDrive.cc)。这不是逐滚子接触仿真，也没有验证实车电机、轮地附着力和制动性能。

四轮半径由导出网格测得约 0.06505 m；轮速上限暂取 60 rad/s。三个机构关节使用临时位置控制器，P=120、D=8、输出限幅 ±10 Nm。这些值用于检查运动响应，不是实车标定参数。动态场景未启用机器人内部自碰撞，因此另用原始 STL 做独立网格检查。

## 四轮运动学

轮子中心约位于 `(±0.20717, ±0.20717)` m。根据各关节轴向计算的正转滚动方向依次约为 135°、45°、-45°、-135°。

由此得到的 4×3 轮速矩阵秩为 3，奇异值约为 21.74088、21.74013、9.00795，能够独立控制 `vx`、`vy` 和 `omega`。这说明几何布局成立，不等于确认了真实轮子牵引力和执行器能力。

## 动态测试

分别在平面和原 RMUC 2027 地图上运行约 28.58 s 仿真时间，发送相同的指令序列。表中速度取每个动作最后 0.5 s 的实测平均值。

| 动作 | 指令 | 平地实测 | 2027 场地实测 |
|---|---|---|---|
| 前进 | vx=0.200 m/s | vx=0.20001 m/s | vx=0.20196 m/s，同时 vy=-0.05176 m/s |
| 横移 | vy=0.200 m/s | vy=0.20001 m/s | vy=0.15069 m/s |
| 旋转 | omega=0.300 rad/s | omega=0.30000 rad/s | omega=0.29829 rad/s，同时存在平移 |
| 停发速度指令 2 s | 超时后目标为零 | 平面速度约 0.000416 m/s | 平面速度仍约 0.050998 m/s |

平地前进和横移每段约移动 0.464 m，旋转段约转过 0.744 rad，收到的位姿、速度均为有限值。平地没有观察到倾覆。

2027 场景中的约 1.5° 坡面会产生持续漂移：前进时偏离横向，向上坡方向横移时速度偏低，零指令时仍下滑。现有比例速度控制可以减速，但不能保证坡面位置保持，需要位置闭环、合适的重力补偿或经验证的驻停策略。

![相同指令序列下的平地与地图轨迹](assets/robot_motion_trajectories.png)

红色线段包含零速度、超时等待和机构测试阶段。地图中这些阶段仍产生明显位移。

## 三个机构关节

下面的小角度目标均能到达附近，并能返回零位附近；保持时存在重力造成的稳态误差。

| 关节名称 | 目标 rad | 平地实测 rad | 地图实测 rad |
|---|---:|---:|---:|
| `gimbal_base_link` | 0.350 | 0.35000 | 0.35025 |
| `gimbal_pitch_link` | 0.400 | 0.41079 | 0.40941 |
| `gimbal_link` | -0.250 | -0.23155 | -0.23152 |

`gimbal_base_link` 的正轴在底盘系中约为 -Z；另外两个关节在零位时的轴约为相反方向的水平轴。接入控制器前应根据实际机构确认角色和正负号。

## 原始网格的机构干涉

使用 FCL 0.7 对原始 STL 和 URDF 正运动学产生的 132 个离散姿态进行三角面相交检查，包含各关节独立采样、后两个关节的组合姿态，以及动态测试中的实际关节角。

直接父子连杆对未检查，以避免把关节连接处的接触混入结果；其机械间隙仍需单独核对。以下是发现的新相交示例，其他机构关节保持零位：

| 关节角 | 涉及连杆 | 结论 |
|---|---|---|
| `gimbal_pitch_link=1.48 rad`，约 84.8° | `base_link` 与 `Link_7` | 上限附近有新增网格相交，接触点报告达到毫米量级 |
| `gimbal_link=0.95994 rad`，约 55.0° | `base_link` 与 `Link_7` | 有新增网格相交 |
| `gimbal_link=1.05747 rad`，约 60.6° | `base_link`、`Link_5` 与 `Link_7` | 同时出现两组相交 |
| `gimbal_link=1.155 rad`，约 66.2° | `Link_5` 与 `Link_7` | URDF 上限处仍存在相交 |

零位的 `base_link` 与 `Link_6` 也被检测为接触，但前几个接触点报告深度仅约 1e-8 m，应视为共面/导出精度现象核查，不能据此判定严重穿模。机构运动后该对连杆的一些局部接触达到亚毫米量级，仍应结合装配间隙检查。

12 个采样姿态出现了相对零位新增的接触对。所测姿态中没有发现机构连杆进入平地地面以下，但这不覆盖未采样角度、任意三关节组合或相邻连杆干涉。FCL 的三角面接触深度也不代表整个实体的全局穿透量。

因此不能直接把 URDF 的上下限当作全行程可用范围。应先核对 CAD 的关节约束、实际装配与运动耦合，再制定碰撞感知的联合限位。

## 当前启动链的接入缺口

缺口不止是底盘连杆名称：

1. `simulation_model()` 按配置寻找 `chassis_link` 和 `front_left_joint` 等轮关节，当前导出模型则使用 `base_link` 和 `omni_wheel1` 等名称。
2. `add_sentry_plugins()` 需要 `roll_joint`、`big_yaw_joint`、`small_yaw_joint`、`pitch_joint`，并在 `pitch_link`、`lidar_link` 上添加传感器；当前模型没有这些定义。
3. `IgnGimbalEncoder` 在缺少 `roll_joint` 或 `big_yaw_joint` 时直接丢弃关节反馈；`TerrainController` 因此不能进入 READY，`ChassisController` 的许可检查会持续阻止底盘命令。

相关实现为 [`simulation.py`](../simulator/simulator/simulation.py)、[`gz_gimbal_encoder.cpp`](../gazebo/gz_base/src/gz_module/gz_gimbal_encoder.cpp)、[`terrain_controller.cpp`](../gazebo/gz_base/src/terrain_controller.cpp) 和 [`chassis_controller.cpp`](../gazebo/gz_base/src/chassis_controller.cpp)。应按新机构的实际自由度调整完整接口映射，不能仅重命名第一个报错的连杆。

## 下一步优先项

1. 确认大角度干涉来自真实行程、导出关节关系还是缺失的机械耦合，制定可信的联合限位。
2. 保留视觉 STL，制作并验证可实时运行的碰撞模型。
3. 保留现有 Controller / gz_module / RobotBase 分层，接通新版的驱动、反馈与机构状态。
4. 加入坡面位置保持后，再验证停车、过洞和自主导航。

## 证据与重跑

验证目录包含 `model_metadata.json`、两个测试世界、桥接配置、`motion_probe.py`、`flat_result.json`、`rmuc2027_result.json`、原始里程计、`summary.json`、`self_collision_result.json`、`contact_details.tsv` 和碰撞检查程序。测试进程已退出，原模型文件保持不变。

在已加载工作区环境的终端，可用独立 ROS 域和 Gazebo partition 重跑某个场景：

```zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
validation_dir=/home/luojiafox/lfsentry_ws26/validation/new_robot_motion_check_20261025_160011
IGN_PARTITION=robot_motion_recheck ROS_DOMAIN_ID=127 ROS_LOCALHOST_ONLY=1 \
  /usr/bin/python3 "$validation_dir/motion_probe.py" flat
# 场景参数改为 rmuc2027 可重跑地图测试
```
