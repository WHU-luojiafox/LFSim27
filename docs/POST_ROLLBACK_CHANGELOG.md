# 导航回退后修改记录与 Git 提交说明

记录范围：2026-11-13 将导航执行/过洞回退到指定仓库版本起，至 2026-11-15 本次洞轴及定位适配。

## 按阶段记录的实际操作

### 2026-11-13：移植回退导航，保留建图/定位/仿真

恢复 `nav_executor_omni` 的配置结构、初始化、navigation.yaml、omni_geometry 和 path_executor。撤销当时后加的 `lock_big_yaw_when_folded` 及路径朝向替代分支，integration.py 停止传该参数；当时洞内恢复跟随实测大 Yaw。原几何回归测试暂时撤出，默认 Release 构建、ROS 仿真时钟与反馈采样继续保留。公共消息 29 个文件已一致，因此没有另建接口包或覆盖其他服务。

更新 `demo.md`、根 README、NAVIGATION_INTEGRATION 和 NAVIGATION_ROLLBACK；随后整理 Foxglove 桥接/客户端、地图点击目标、自动模式、实时建图、保存及过洞演示的启动说明。

当时验证：19 包构建；14 项 Python 检查；真值隔离洞口自动折叠/穿洞/恢复/停车通过，真实目标误差约 6.9 cm。完整场地真实 LIO 的短程普通目标通过，误差约 7.9 cm，并验证建图保存。短程及真值验证不代表完整场地 LIO 过洞已通过。回退后暴露了坡面邻接洞口时的包络不一致。

### 2026-11-13：补标语义地图漏标障碍

对照场地 STL/PCD，只将原平地改为障碍。新增实体障碍 1571 格，场外/边界 37250 格，合计 38821 格；原坡、台阶、洞口及方向保持。原生 map_server 验证新增栅格生效。栅格保持 `600×360 @ 0.05 m`，没有预先按车体膨胀原图。

### 2026-11-14：修复规划与过洞包络不一致

修改 `omni_geometry.cpp`，按完整车体覆盖的 HOLE 区域选择折叠形态和通行方向，修复中心位于坡面而前部已覆盖洞口时误用正常高度的问题。补回 CMake 回归测试，保留真实障碍、净高及完整足迹检查。比赛地图入口六个误封点从代价 255 恢复为 0。

### 2026-11-14：修正西侧洞口侧墙标注与实际净宽

局部原 HOLE 标注超出了实体净宽，按 STL 修正 171 格：`6→0` 100 格、`6→1` 70 格、`2→1` 1 格；去除 170 格虚假 HOLE，其他洞口保持不变。

在 `autonomy.yaml/navigation.hole.tunnels.west_low_passage` 增加：中心 `(9.314477,2.764312)`、yaw `-π/2`、长度 `0.360 m`、宽 `0.800 m`、高 `0.250 m`。5 cm 栅格保守留 75 cm 通行带，完整车体与运动扫掠还要通过实体 tunnel 约束。

### 2026-11-15：按诊断实施洞轴、过滤及定位健康适配

1. 新增 `common/passage_axis.hpp`：从不可变路线段匹配实测洞口；统一中心和轴方向，反向通过时翻转轴；其他洞口保留语义回退，不用移动云台来定义洞轴。
2. `path_executor.cpp`：准备对齐、准入、直通纠偏和 MPC 后备统一轴；用实际底盘朝向判断对齐。先认证洞外侧向对中、再认证沿轴通过两段完整扫掠；避免把“斜向直达远端出口不可行”误判为不能在洞外对中。依据剩余侧向余量减小前进量，保留第 0 步及完整制动扫掠保护。实际匹配采用现有 tunnel 参数，未放宽洞宽或缩小机器人。
3. `hole_blockage.cpp`：静态直通阻挡也接入既有等待/沿已走轨迹回退；回退仍固定洞轴。只有当前足迹和退出扫掠合法时才动；已贴墙时保持折叠并输出无法安全回退的原因。
4. `navigation.hole.heading_tolerance=0.025 rad`；仍从统一 autonomy.yaml 传入，不增加第二套尺寸/洞口配置。折叠/恢复关节目标和机械限位保留。
5. `lidar_preprocess.py`：从模型配置加载各连杆 box/cylinder/convex mesh 碰撞几何，通过扫描时刻 TF 过滤自身点，padding 为 5 mm。覆盖折叠、恢复和中间姿态，替代包含大量空白的整车圆柱。独立入口无模型参数时保留原过滤参数兼容性。
6. `small_glim_sim.launch.py` 传入模型配置和 IMU 权重；LIO 的 local map 输入已经过滤，取消 map_server 对该输入的第二次圆柱/最小半径裁剪，避免再次删除近墙点。真值模式仍保留旧过滤方式。
7. 虚拟 IMU 在 desktop_robot.yaml 从 200 Hz 改为 1000 Hz，与 1 ms 物理步长配合。仿真 `imu_saturation_mult=3` 使用现有轴向权重机制：饱和轴标准差倍率 3，协方差对应 9 倍；保留原加速度，不做任意裁剪。未改硬件默认参数或将此项当唯一修复。
8. `odom_localizer` 增加 `source.prefer_recent`，通用默认 false，仿真启用 true，以单帧近期扫描、0.3 s 周期校验当前区域，避免转向时把不同 LIO 误差的三帧叠成非刚性点云，不只接受历史子地图。信息矩阵、有限值和变换跳变检查保留。近期扫描使用联合质量门限：重叠率至少 0.35、匹配点至少 300、归一化残差不超过 0.10（原 0.30；试验中的 0.03 对坡顶正常残差 0.0303 过严）、单次更新平移不超过 0.10 m（原 0.20 m）、旋转不超过 0.05 rad（原 0.10 rad）；迭代上限从 16 提到 32。默认通用配置不按此放宽重叠率，数值从仿真统一 lio 配置传入。至少 3 帧不同时间戳的扫描连续失败，且距上次成功配准超过 `lio.registration_failure_timeout=1.0 s` 时，`current_source_valid=false`；状态给出失败计数；相同扫描不会因 wall timer 重试而重复累加。近期模式的新鲜度只取近期扫描时间，不由子地图更新时间替代。
9. `localization_body` 检测有限值、平移/旋转连续性；超过宽于模型能力的门限时锁存 `lio_discontinuity`，停止发布异常底盘 TF。监督节点同时检查该 ready 和配准当前有效性，通过现有控制仲裁关闭自动运动。恢复要先重新定位/重启定位链路并重新使能自动，不自动续跑异常旧命令。
10. 仿真停车反馈修复：长路线中实际底盘位姿在约 61–69 s 连续不变，但瞬时 odom yaw rate 恒为约 -0.0512 rad/s，原 0.03 rad/s、0.2 s 停车确认不能完成，导致 stopping_for_fold 直至超时。`ImportedPoseController` 改用新鲜底盘位姿的连续时间窗确认停车；线速度、转速和时间阈值保持原值，持续真实转动/滑动、重复时间戳或无效位姿不能通过。导航 LIO 没有使用真值修正；此处是原有仿真执行器本地停车反馈的确认方式调整。
11. 恢复完成后，本次位置目标继续保持洞轴朝向，不在出口坡面无请求地转回默认世界零度。使用原 MPC 的普通跟随/驻点朝向参数，不把普通路段伪装为地形模式；换目标或显式 spin 请求清除保持。新旧朝向切换清除 MPC 热启动。四轴恢复零位及完成握手仍先于继续移动。
12. 配准增加成功初始化后的慢变 `map→odom` 软先验，平移/旋转标准差分别为 0.05 m、0.03 rad。限制局部优化跳到约 1 m 外相似平面的极小值；不使用仿真真值作为导航输入。初始化仍按点云独立验收；通用默认关闭，仿真入口开启。配准结束重新计算点云自身的残差、匹配数和信息矩阵，质量门禁不计先验贡献。
13. 为使该先验正确参与 LM 试探步，修复 common_libs 中 small_gicp 的一处错误：`general_factor.update_error(..., &e)` 改为 `&new_e`。原代码将候选先验加到了旧目标而非候选目标；在原 NullFactor 下无影响，为启用先验必须修复。回归使用归档旧头文件先失败（退出码 2），当前代码通过；同时验证禁用先验的兼容行为与点云信息矩阵不被先验伪造。
14. 新增原生洞轴、停车位姿窗口、先验目标回归，自体过滤形态回归和定位连续性回归；同步 demo、NAVIGATION_INTEGRATION、NAVIGATION_ROLLBACK 及本提交记录。

## 文件操作索引

阶段名称对应上述记录，便于分别选择仓库提交。初始 rollback 的移除/恢复也是历史操作，最终是否存在以当前工作区为准。

| 文件 | 涉及阶段 |
| --- | --- |
| `LFSentryNav27/nav_executor_omni/CMakeLists.txt` | nav_rollback_migration → hole_envelope_consistency → passage_control_fix |
| `LFSentryNav27/nav_executor_omni/config/navigation.yaml` | nav_rollback_migration |
| `LFSentryNav27/nav_executor_omni/include/nav_executor_omni/common/omni_config.hpp` | nav_rollback_migration |
| `LFSentryNav27/nav_executor_omni/include/nav_executor_omni/common/passage_axis.hpp` | passage_control_fix |
| `LFSentryNav27/nav_executor_omni/include/nav_executor_omni/path_executor/path_executor.hpp` | passage_control_fix |
| `LFSentryNav27/nav_executor_omni/src/common/environment/omni_geometry.cpp` | nav_rollback_migration → hole_envelope_consistency |
| `LFSentryNav27/nav_executor_omni/src/nav_executor_omni_init.cpp` | nav_rollback_migration |
| `LFSentryNav27/nav_executor_omni/src/path_executor/hole_blockage.cpp` | passage_control_fix |
| `LFSentryNav27/nav_executor_omni/src/path_executor/path_executor.cpp` | nav_rollback_migration → passage_control_fix |
| `LFSentryNav27/nav_executor_omni/test/test_hole_terrain_geometry.cpp` | nav_rollback_migration → hole_envelope_consistency → hole_width_fix |
| `LFSentryNav27/nav_executor_omni/test/test_passage_axis.cpp` | passage_control_fix |
| `LFSentryNav27/odom_localizer/config/params.yaml` | passage_control_fix |
| `LFSentryNav27/odom_localizer/src/odom_localizer_node.cpp` | passage_control_fix |
| `LFSim27/description/config/desktop_robot.yaml` | passage_control_fix |
| `LFSim27/docs/NAVIGATION_INTEGRATION.md` | nav_rollback_migration → hole_envelope_consistency → hole_width_fix → passage_control_fix |
| `LFSim27/docs/NAVIGATION_ROLLBACK.md` | nav_rollback_migration → hole_envelope_consistency → hole_width_fix → passage_control_fix |
| `LFSim27/simulator/config/autonomy.yaml` | hole_width_fix → passage_control_fix |
| `LFSim27/simulator/launch/autonomy_sim.launch.py` | passage_control_fix |
| `LFSim27/simulator/launch/small_glim_sim.launch.py` | passage_control_fix |
| `LFSim27/simulator/resource/maps/RMUC2027_V1.0.0.msgpack` | semantic_obstacles → hole_width_fix |
| `LFSim27/simulator/simulator/integration.py` | nav_rollback_migration → passage_control_fix |
| `LFSim27/simulator/simulator/integration_supervisor.py` | passage_control_fix |
| `LFSim27/simulator/simulator/lidar_preprocess.py` | passage_control_fix |
| `LFSim27/simulator/simulator/localization_body.py` | passage_control_fix |
| `LFSim27/simulator/test/test_lidar_preprocess.py` | passage_control_fix |
| `LFSim27/simulator/test/test_localization_continuity.py` | passage_control_fix |
| `LFSim27/simulator/test/test_passage_map.py` | hole_width_fix |
| `README.md` | nav_rollback_migration |
| `demo.md` | nav_rollback_migration → hole_envelope_consistency → hole_width_fix → passage_control_fix |

本文件 `LFSim27/docs/POST_ROLLBACK_CHANGELOG.md` 为本次新增提交记录；后续实测又补入以下仿真执行器文件：

| 文件 | 本次作用 |
| --- | --- |
| `LFSim27/gazebo/gz_base/include/gz_base/stopped_pose_window.hpp` | 按新鲜位姿和原阈值确认连续停车 |
| `LFSim27/gazebo/gz_base/include/gz_base/imported_pose_controller.hpp` | 保存停车窗口状态 |
| `LFSim27/gazebo/gz_base/src/imported_pose_controller.cpp` | 接入折叠/恢复停车确认，保留关节目标及后续握手 |
| `LFSim27/gazebo/gz_base/test/test_stopped_pose_window.cpp` | 静止、实际慢转/滑移、重复时间戳和非有限值回归 |
| `LFSim27/gazebo/gz_base/CMakeLists.txt` | 注册停车窗口原生测试 |
| `LFSentryNav27/odom_localizer/src/pose_prior.hpp` | 成功初始化后的地图校正软先验 |
| `LFSentryNav27/odom_localizer/test/test_pose_prior.cpp`、`LFSentryNav27/odom_localizer/CMakeLists.txt` | 先验最优解、联合目标、禁用兼容及信息来源回归 |
| `LFSentryCommon27/common_libs/include/small_gicp/registration/optimizer.hpp` | LM 候选目标的一行错误修复 |
| `LFSentryNav27/nav_executor_omni/include/nav_executor_omni/path_executor/mpc/mpc_solver.hpp`、`LFSentryNav27/nav_executor_omni/src/path_executor/mpc/mpc_solver.cpp` | 在原 MPC 中更新普通路段/驻点的机体朝向并清除热启动 |

`semantic_obstacles` 只修改地图；启动/诊断产生的日志、临时探针、实验库及 build/install 不在生产代码提交清单。说明文件在备份和当前文件之间的调整已归入启动文档阶段；没有可靠快照的中间编辑细节不臆造逐次命令。

## 本次验证与最终结果

- 最终 19 包构建通过。Python 17 项回归通过；指定原生回归 4 项通过：HOLE 包络/扫掠、实测洞轴、停车位姿窗口、先验与 LM 联合目标。
- 两项实际 ROS 故障注入通过：异常定位不发布底盘 TF、不自动清锁；配准无效和定位突跳均关闭导航就绪状态。
- LM 目标回归用归档旧头文件先失败（退出码 2），当前代码通过；禁用先验行为兼容。原始停车反馈回放 388 个样本，原门禁未完成连续停车确认，新窗口在仿真 59.715 s 确认静止；持续真实慢转/滑移仍不能通过。

最终两组均使用生产启动链、当前模型、真实 small_glim/odom_localizer，未以真值替代导航定位。真值只用于独立测量；原生仿真执行器本身已有的底盘里程计继续用于机械停车反馈。全过程保持自动且健康，没有中途人工重新使能。

| 验收 | 近洞起步 `fixed_near_prior` | 普通出生点至原用户目标 `full_fixed_prior` |
| --- | --- | --- |
| 洞外折叠、实体穿洞、整车出洞、四轴恢复、自动到点停车 | 全部通过 | 全部通过 |
| 真实目标平面误差 | 0.10783 m | 0.07329 m |
| 停车时估计位置与真值的三维差 | 0.17075 m | 0.00898 m |
| 坡顶最大定位差，按 TF 时间对齐 | 0.14695 m | 0.22925 m |
| 坡顶实际朝向相对实测洞轴最大偏角 | 0.388° | 0.224° |
| 坡顶驱动力峰值，原上限仍为 150 N | 64.04 N | 58.62 N |
| base_link / Link_10 / Link_17 接触记录 | 均无接触消息 | 均无接触消息 |

长路线关键时刻（仿真秒）：63.973 折叠完成；70.810 进入实体洞区；74.881 整车出洞；82.101 恢复完成；90.677 到点静止。真实目标为 `(9.362561,1.153183)`；近洞组目标为 `(9.36,1.15)`。

到点诊断精度阈值为真实平面误差 <0.20 m；生产导航估计到点阈值仍为配置的 0.15 m。静止验收检查连续 0.5 秒位姿变化，且全过程自动模式未解除；不把“保护停车时恰好已靠近目标”算成自动通过。最终证据：`validation/passage_control_fix_20261115_192114/final_results.json`、`final_comparison.png`、各组 `result.json` / `trace.jsonl` / 接触记录。

已知局限：当前验证说明西侧洞口这两种起点能完成导航过洞，不能宣称高精度定位在全部工况通过。坡顶定位差曾达约 23 cm，近洞组终点定位差约 17 cm；主动大角度旋转、反向物理过洞、其他洞口和其他模型仍需单独回归。定位失效仍停车，不自动继续旧命令。

中间验证记录均保留，不混入最终通过统计：

| 中间组/操作 | 发现及处理 |
| --- | --- |
| 初轮及 v2 | 相同时间戳重复计失败、恢复后短时重叠率下降；修复去重，并引入连续失败窗口与近期扫描联合判据。 |
| recent_quality / single_scan / heading_hold | 已有实体出洞/恢复，但终点前失去自动；收紧验收条件，加入同目标洞轴保持，不把近目标保护停车算成功。理想 IMU 固定零偏对照未解决问题，没有采用该参数。 |
| verified / final_pass | 近洞 verified 曾全程通过；长路线暴露偏心入口直通认证，改为先侧向对中再沿轴通过。后续仍见 ICP 跳向远处相似面，补入慢变先验、点云独立质量重算及 LM 候选目标修复。 |

可重复的构建与回归命令（在工作区根目录、ROS Humble 环境执行）：

```bash
./tools/build_lfsim27.sh --parallel-workers 2
source /opt/ros/humble/setup.bash
source install/setup.bash
ctest --test-dir build/nav_executor_omni --output-on-failure
ctest --test-dir build/gz_base -R '^stopped_pose_window$' --output-on-failure
ctest --test-dir build/odom_localizer -R '^pose_prior_objective$' --output-on-failure
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q \
  src/LF_Simulation/LFSim27/simulator/test/test_lidar_preprocess.py \
  src/LF_Simulation/LFSim27/simulator/test/test_localization_continuity.py \
  src/LF_Simulation/LFSim27/simulator/test/test_integration.py \
  src/LF_Simulation/LFSim27/simulator/test/test_passage_map.py \
  src/LF_Simulation/LFSim27/simulator/test/test_hole_demo.py
```

运动验证以实际 Gazebo 真值检验完整出洞、恢复和真实到点误差；真值只用于观察，没有反馈给真实 LIO 控制链。完成判据还要求全程保持自动且健康；用连续 0.5 秒的底盘位姿变化验证静止，等效平移/转动阈值分别为 0.02 m/s、0.03 rad/s，避免仿真瞬时速度反馈与位姿不一致时误判。

## Git 提交范围与建议说明

`LF_Simulation` 根本身没有 `.git`；`LFSim27`、`LFSentryNav27`、`LFSentryCommon27` 是三个独立仓库，因此无法用一次普通 commit 包含全部目录。此记录放在 LFSim27/docs 中，便于随仿真适配一起提交。

本次开始前 LFSim27 已有大量暂存的历史模型/仿真迁移内容和少量临时文件；本任务未更改暂存区。提交前应分别检查各仓库 `git diff`、`git diff --cached`，按本表选择文件，避免把回退前的模型迁移、临时 `.pyc`、运行文件和不相关修改混在本次提交。根目录 demo.md/README.md 不属于这三个子仓库，需由实际承载它们的上层工程另行版本化。

建议导航仓库提交信息：

```text
fix(nav): 按实测洞轴修复折叠过洞导向

以 78dff99 为导航基础，保留仿真时钟和反馈适配。
统一完整车身的 HOLE 规划与执行几何，保留实际洞口净空约束。
对齐、直通、MPC 后备控制和回退共用固定的实测洞轴。
保留碰撞与制动扫掠检查，根据当前定位有效性放行运动。
增加洞轴与地形包络回归测试。
```

建议仿真仓库提交信息：

```text
fix(sim): 接入实测洞口约束与当前扫描定位

补齐障碍物标注，按实体净宽修正西侧洞口。
保留逐洞参数配置与已确认的折叠、恢复关节目标。
按扫描时刻的关节碰撞几何过滤雷达自身回波。
虚拟 IMU 采样率与物理步长配合，降低冲击测量的权重。
定位不连续时停车，沿用原有控制模式恢复流程。
记录启动方式、回退来源、验证结果和回退后的改动。
```

公共消息接口没有变更；公共仓库仅新增上述 small_gicp LM 目标函数修复，需要独立提交：

```text
fix(common): 修复 LM 候选目标中的通用因子误差计算

将候选先验误差累加到 new_e，避免修改旧目标值 e。
保留 NullFactor 的原有行为，并验证正则化目标函数回归。
```

公共仓库中已有的 rosbag_recorder 修改在回退前就已存在，本次没有修改，不应冒充本次新增。以上是待用户审阅的提交说明，不代表已创建提交。

## 备份与可恢复证据

本次修改前备份：`backups/passage_control_fix_20261115_192114/source_before.tar.gz`，719 个常规文件逐一 SHA256 校验；各仓库原工作区/暂存区 diff 和状态均已保存。当前差异清单见同名 validation 目录 `changes.json`；跨阶段文件索引见 `post_rollback_file_operations.json`。

历史资料和验证路径以 `/home/luojiafox/lfsentry_ws26/` 为根。恢复时只选需恢复的文件；先保留后来新增的改动，不整目录覆盖。本文中的历史验收按各阶段记录标明局限，不能用真值测试或旧版本通过替代当前完整雷达导航验证。
