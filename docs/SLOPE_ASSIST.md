# IMU 坡面辅助

坡面辅助运行在原生 C++ `OmniDrive` 中，手动驾驶和自动导航共用。
它在保持目标速度的同时补偿坡面上的重力分量，并用有限速度积分克服低速入坡阻力。

## 配置入口

参数统一放在 [omni_drive.yaml](../simulator/config/omni_drive.yaml) 的 `slope_assist` 段。
机器人总质量由实际 SDF 各 link 的惯性质量求和，IMU link/topic 由模型配置生成，
没有另一套质量或安装角标定。当前四轴模型有雷达 IMU，辅助默认开启；
没有该 IMU 的旧模型自动关闭此功能。

| 参数 | 当前值 | 用途 |
|---|---|---|
| `enabled` | `true` | 启用坡面辅助 |
| `enter_angle` | 5°，配置单位 rad | 进入判坡阈值 |
| `exit_angle` | 3°，配置单位 rad | 退出阈值，形成滞回 |
| `enter_time` / `exit_time` | 0.20 / 0.40 s | 判坡持续时间，使用仿真时间 |
| `filter_time` | 0.15 s | 底盘重力向量滤波时间常数 |
| `imu_timeout` | 0.15 s | IMU 新鲜度上限 |
| `support_timeout` | 0.10 s | 失去支撑/剧烈冲击持续到此时退出自动；驱动力立即撤掉 |
| `max_angle` | 28°，配置单位 rad | 超过该倾角停止运动输出 |
| `gravity_gain` | 1.0 | 重力补偿比例 |
| `integral_gain` / `integral_limit` | 120 N/m / 80 N | 有限速度积分，用于入坡和坡顶接触阻力，仍受 150 N 合力上限约束 |
| `force_rate` | 300 N/s | 重力补偿力变化率上限 |
| `slip_speed` | 0.12 m/s | 轮速反算运动与车体实测运动的差值阈值 |
| `slip_ratio` | 0.75 | 沿指令方向的实际进度低于指令速度的 25% 时参与判定 |
| `slip_time` | 1.5 s | 轮体速度持续不一致后触发保护 |
| `clear_time` | 0.5 s | 零速请求且车身停稳后解除保护所需时间 |

原有 `max_force: 150.0` 限制**比例反馈力、有限积分与重力补偿的合力**，`max_torque`、轮速限制和
模型中的平移、转向速度上限继续生效。默认模型的合速度上限仍为 0.3 m/s。
修改配置后重新构建并启动仿真，不要使用尚未更新的安装目录。

## 姿态与控制链

```text
雷达 IMU 的 ENU 姿态
  + 同一采样时刻的 sensor → chassis 安装/关节旋转
  → 底盘坐标系重力向量 → 滤波、滞回判坡
  → 重力补偿 + 原速度比例反馈 + 有限积分 → 合力限幅 → Gazebo 物理引擎

ROS 速度指令 → CommandMux → ChassisController → gz_module → OmniDrive
```

驱动订阅原生 Gazebo IMU，保存短时间的实际关节安装旋转历史，按 IMU 时间戳匹配。
安装倾角和大 Yaw 转动会被扣除；判坡姿态来自 IMU，而不是直接使用车体真值姿态。
安装旋转在 Gazebo 内由物理关节变换计算，与 ROS TF 表达的机械关系一致。

辅助力沿底盘平面反向抵消重力；上坡增加牵引，下坡产生对应制动力。
前轮刚接触坡面时车身可能还未倾斜，低速入坡由速度积分逐步建立驱动力。
积分带合力饱和抑制与独立限幅，超速后快速释放；停车、纯转向、反向请求和故障时清零。
边走边转时按实测底盘转速变换已积累的力，保持其世界方向连续，允许爬坡中修正朝向。
平移停车阈值为 0.005 m/s，导航在约 0.02 m/s 入坡时仍持续建立驱动力。
它在平地也可补偿小的速度跟踪偏差；`slope_active` 专门表示 IMU 重力补偿是否激活。
零速命令仍保留有效 IMU 下的重力补偿，用于坡面停车保持。
IMU 过期/非法或倾角超限时撤销辅助并停止运动请求。
检测到失去支撑或剧烈冲击时立即把轮速命令、底盘力和扭矩归零；持续 0.1 秒后
标记驱动未就绪、退出自动。短于该时长的接缝冲击只暂停输出，恢复支撑后继续原控制，
保留暂停前的控制状态，避免连续尖峰反复清掉补偿力。持续异常时仍清空辅助状态。
原生电源使能通过 `gz_module` 传给驱动，断电时立即撤销全部驱动力。

轮速反算与车速明显不一致、且沿指令方向没有足够进度时，保护会锁存。
先允许有限积分建立驱动力，在积分达到限值的 80%，或合力达到上限的 95% 后，
才计入持续 1.5 秒的无进度判定，避免在尚未充分尝试增力时就宣布受阻。
因此，平地以 0.2 m/s 对墙持续请求运动时，建力与判定总时长约为 4.2 秒，
不是从请求开始就固定 1.5 秒；合力始终限制在 150 N。
边走边转同样先完成有限增力尝试，再判定持续受阻；纯转向不积累平移积分。
它是轮体速度/无进度保护，不是接触力测量；碰撞卡住和轮子打滑都可能触发。
零速请求并停稳 0.5 秒后锁存解除；自动导航因保护退回手动后，需要再次按 `A`。

## 在 Foxglove 中观察

添加 **Raw Messages** 面板，选择 `/sim/drive_status`。也可以运行：

```zsh
source /opt/ros/humble/setup.zsh
source /home/luojiafox/lfsentry_ws26/install/setup.zsh
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
ros2 topic echo /sim/drive_status
```

| 字段 | 含义 |
|---|---|
| `enabled` | 此模型是否启用坡面辅助，不表示电源使能 |
| `ready` / `reason` | 驱动是否就绪及原因 |
| `propulsion_allowed` | 是否允许当前物理步输出；短暂冲击时为 false，但 ready 可暂时保持 true |
| `slope_active` / `tilt_deg` | 坡面辅助是否启用、底盘倾角 |
| `imu_age_s` | IMU 数据年龄，单位为仿真秒 |
| `gravity_force_xy` | 底盘坐标系补偿力，单位 N |
| `velocity_integral_force_xy` | 有限速度积分产生的力，单位 N |
| `applied_force_xy` | 最终施加的底盘平面力，单位 N |
| `target_velocity` / `body_velocity` | `[vx, vy, omega]` 指令与实测值 |
| `slip_speed_mps` / `slip_duration_s` | 轮体速度差与持续时间 |
| `traction_blocked` | 是否已锁存无进度保护 |

正常平地的 `reason` 为 `flat`，坡面辅助为 `slope_assist`。
`support_transient` 表示瞬时冲击暂停，底盘输出为零。
`traction_blocked`、`imu_unavailable`、`tilt_limit`、`unsupported_or_impact` 和
`power_disabled` 等原因会使 `ready` 为 `false`。
集成启动会监测该状态；异常或状态断流时，`/sim/integration_status` 给出 `drive_*` 原因，
自动模式停车并退回手动。`--mapping` 的录包也包含这个状态话题。

## 验证与范围

隔离的物理回归使用当前 24 kg 四轴机器人、真实轮地碰撞、原生 IMU 和 C++ 控制链，
建立连续的 20° 上坡、平台、下坡与阻挡墙：

- 关闭辅助时，机器人停滞在坡道入口，并出现侧向滑移。
- 开启后，上下坡均能跟随 0.20 m/s 指令，补偿力约为 ±80 N。
- 上下坡停车后位移约 1 cm；越过坡顶后辅助退出。
- 大 Yaw 转动不误触发平地补偿；堵转、零速复位和断电撤销驱动力通过。
- 最终回归中最大合力约 103.3 N；上下坡稳定段跟随 0.20 m/s 指令。
- 下坡入口有短时速度波动，最大实测速度约 0.336 m/s。
  模型的 0.3 m/s 是目标指令上限，接缝碰撞和重力作用下的瞬态实测速度可能超过它，
  不能把该指令上限视为严格的物理速度约束。

回归脚本：[smoke_slope_assist.py](../simulator/test/smoke_slope_assist.py)。
在已加载本工作区 ROS 环境的终端执行：

```bash
python3 /home/luojiafox/lfsentry_ws26/src/LF_Simulation/LFSim27/simulator/test/smoke_slope_assist.py \
  --output /tmp/lfsim_slope_regression
```

它会自行启动并清理隔离的测试仿真。输出目录应使用新的空目录。
测试使用的就绪心跳仅是物理控制夹具输入，不代表雷达定位或完整导航验证。

### 实际 RMUC2027 场地验证

实际雷达、IMU、small_glim、先验配准、感知、语义地图与原生 C++ 控制链已参与测试。
当前并未通过整段场地斜坡通行：从 `(4.5, 8.0)` 驶向 `(8.4, 8.4)` 时，
机器人在约 `(5.81, 8.02)` 的坡顶接触处受阻。倾角约 15.8°，
合力已达到 150 N，实测速度仍接近零，持续无进度后触发 `drive_traction_blocked`。
此时定位、配准、感知和机器人反馈均就绪。

这说明标准长坡回归不能替代场地短坡和坡顶过渡验证；还需检查车体碰撞几何、
轮距及坡顶接缝处的通行姿态，才能确定该卡滞的具体接触原因。
因此正式 `autonomy.yaml` 保持 `navigation.enable_slopes: false`，
手动驾驶仍使用本辅助，自动导航不会默认规划穿越这些斜坡。

此外，在非常靠近坡口的位置停车后立即换向，曾出现导航输出近零速度的停滞。
该现象发生在驱动之前，增加驱动力无法解决零速度请求；需要单独检查导航参考速度与热启动。
测试到点位置应选在有接近空间的普通地面。

完整记录：`/home/luojiafox/lfsentry_ws26/validation/slope_assist_20261101_220658/`。
其中 `field/result.json` 保留未通过的场地结果，不能将标准坡道通过解释为整场通过。

这里实现的是仿真的等效驱动力补偿，尚未建立电机电流、功率消耗和温度模型。
模型中未知的实车标定仍保留未知；当前验证不等同于实车爬坡能力标定。
