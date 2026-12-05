# 新版 robot.urdf 替换与验证

当前模型已新增独立大 Yaw，2027 入口默认使用四轴版本；最新状态见[四轴适配说明](FOUR_AXIS_ADAPTATION.md)。本文保留此前三轴模型导入阶段的原始检查记录。

验证日期：2026-10-25。环境：ROS 2 Humble、Gazebo Fortress。

结论：新版已完整替换旧版，之前约 3.61° 的坐标倾斜已修正，四轮已改为 continuous。URDF 解析、网格显示、关节 TF 与基础物理运行通过。原始 STL 碰撞计算较慢，实时仿真需要简化碰撞几何；现有哨兵控制器与传感器接口仍需适配。本次未验证受控行驶、云台保持或自主导航。

后续进行的受控运动、坡面漂移和原始网格干涉检查见[运动可行性记录](ROBOT_MOTION_VALIDATION.md)。

## 替换范围

- 输入：`/home/luojiafox/Desktop/robot/robot.urdf`，本次重新导出时间为 10 月 25 日 15:17。
- 输入 URDF 的 SHA-256：`257d5a32e97a88d7dde8d8f916fe5bd6ccfc356e3ce4c1ef3c765f68bc5b645a`。
- 项目模型：[`description/urdf/robot.urdf`](../description/urdf/robot.urdf)。
- 配套网格：`description/meshes/robot/` 下的 8 个新 STL。
- 预览入口：[`robot_preview.launch.py`](../description/launch/robot_preview.launch.py)。

源码和安装目录中的旧 URDF、旧网格已移除，然后装入新版。8 个网格的哈希均已变化，项目和安装目录中的 STL 均与本次桌面输入匹配，没有残留旧网格。桌面输入文件保持原样。

URDF 仅将 16 处网格引用从 `meshes/...` 改为 `package://description/meshes/robot/...`，其余内容与新导出文件一致。RViz 地面网格高度改为 `z=-0.134351615 m`，与新版零位轮底高度一致。

替换前的模型、README、验证文档、截图及本次新输入已备份至：

```text
/home/luojiafox/lfsentry_ws26/backups/robot_replace_20261025_151911/
  before_replace.tar.gz
  archive.sha256
  old_imported_sha256.json
  source_sha256.json
  source_robot.urdf
  validation/
```

备份中的旧模型和本次新输入已逐文件校验。可在备份目录执行 `sha256sum -c archive.sha256` 复核压缩包。旧版只保留在独立备份中。

## 静态与显示验证

| 检查 | 本次结果 |
|---|---|
| 构建和增量构建 | `./tools/build_lfsim27.sh --packages-select description` 均成功 |
| `check_urdf` | 解析成功；根为 `base_link`，8 个连杆、7 个关节 |
| 关节类型 | 4 个轮关节 continuous，3 个机构关节 revolute |
| 资源完整性 | 16 处网格引用存在，8 个二进制 STL 长度与顶点有限性检查通过 |
| 质量与惯量 | 总质量 24 kg；质量均为正，惯量矩阵正定且满足主惯量三角不等式 |
| 零位包络 | 在 `base_link` 系中约为 0.594 × 0.594 × 0.414 m |
| 网格规模 | 8 个独立 STL 共 1,291,547 个三角面，视觉与碰撞复用网格 |
| 水平校正 | 轮轴平面法向与 `base_link` 的 z 轴夹角约 0.000210°，旧版约 3.61° |
| 轮底高度 | 四轮最低 z 最大差约 0.000001571 m，即 0.00157 mm |
| ROS 运行 | 收到新版模型描述、全部 7 个关节状态与 7 条 TF |
| RViz | 新版完整网格可见，Global Status 为 Ok，见下图 |
| SDF | `ign sdf -p` 转换成功，`ign sdf -k` 返回 `Valid.` |

![新版机器人在 RViz 中的实际显示](assets/robot_preview.png)

四轮零位最低 z 分别约为 -0.134351613、-0.134350054、-0.134350044、-0.134351615 m。原先厘米级的轮底高度差已消除。

`robot_state_publisher` 仍提示 KDL 不支持根连杆惯量；本次 TF 正常，Gazebo 转换也保留了质量与惯量。若需要 KDL 动力学，可以增加无惯量的虚拟根连杆。

## Gazebo 物理验证与性能

原始模型使用安装目录的 STL，出生高度 0.20 m、步长 0.001 s，不安装驱动或关节保持控制器。

| 场景 | 结果 |
|---|---|
| 原始 STL 碰撞，首次测试 | 请求 3000 步，在 30 s 墙钟时限内运行到 0.189 s 仿真时间，测试超时 |
| 原始 STL 碰撞，延长测试 | 完成 1000 步 / 1 s 仿真，用时约 101.12 s 墙钟时间，实时因子约 0.0099 |
| 原始模型反馈 | 1483 条关节反馈（含暂停阶段），每条 7 个关节，所有数值有限；进程正常结束，Gazebo 无加载错误或警告 |
| 原始模型落地姿态 | 1 s 时 `base_link` 高度约 0.134312 m，横滚角约 0.00152° |
| 临时简化碰撞对照 | 碰撞几何改为轮子圆柱、其他连杆箱体；同样完成 1000 步 / 1 s，用时约 1.07 s 墙钟时间 |

对照保留同一套惯量、关节、视觉网格与物理步长，结果表明原始 STL 的接触/碰撞求解是主要性能瓶颈。临时对照模型位于备份的 `validation/collision_diagnostic/`，用于性能诊断，未替换项目中的新原始 URDF，也不代表经过标定的碰撞模型。

无控制器的原始模型在 1 s 时，`gimbal_link` 已运动到约 0.910 rad；需要执行器或保持控制才能验证云台姿态保持。本次不包含长期稳定性或驱动闭环结论。

ROS 预览使用 `ROS_DOMAIN_ID=126`、`ROS_LOCALHOST_ONLY=1`；各 Gazebo 测试使用独立 `IGN_PARTITION`，全部测试均在本机仿真中运行。

## 后续接入事项

1. **碰撞简化。** 保留视觉网格，另行设计低面数或基本几何碰撞体，并校验轮地接触、机身外廓和过洞间隙。
2. **驱动与保持。** 四个 continuous 轮关节未配置力矩、速度上限，需要按执行器参数配置。三个机构关节需要控制与保持逻辑。
3. **控制器映射。** 当前模型为 `base_link`、`Link_1`～`Link_7`；默认配置寻找 `chassis_link`，实际调用 `simulation_model()` 仍报 `Configured base_link is absent from model_sdf`。需匹配四轮和 `big_yaw_joint`、`roll_joint`、`small_yaw_joint`、`pitch_joint`，确认三个现有机构关节的实际含义，并补齐传感器与连杆。
4. **导航包络。** 实际宽度约 0.594 m，不能沿用占位底盘 0.3 m 的宽度；正常、折叠几何与轮参数均需重新配置。

## 预览与复查

```zsh
cd /home/luojiafox/lfsentry_ws26
source /opt/ros/humble/setup.zsh
./tools/build_lfsim27.sh --packages-select description
source install/setup.zsh
ROS_LOCALHOST_ONLY=1 ros2 launch description robot_preview.launch.py
```

该入口由 `joint_state_publisher` 发布零位姿。不需要 GUI 时加 `rviz:=false`。若已有旧预览进程，退出后重新运行以读取新版模型。

```zsh
robot_share="$(ros2 pkg prefix description)/share/description"
check_urdf "$robot_share/urdf/robot.urdf"
ign sdf -p "$robot_share/urdf/robot.urdf" > /tmp/imported_robot.sdf
ign sdf -k /tmp/imported_robot.sdf
```

详细证据位于本次备份的 `validation/`：`static_result.json`、`alignment_result.json`、`preview_result.json`、`gazebo_initial_result.json`、`gazebo_result.json`、`controller_compatibility.json`、构建及运行日志、原始物理反馈、probe 脚本与测试世界。
