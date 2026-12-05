# 导航回退后的持续修改日志

本文件是导航、定位、感知和仿真联调的持续修改日志，起点是 2026-11-13 的导航执行与过洞版本回退。
后续在文末提交范围之前按日期续写，记录问题、实际修改、涉及的仓库和配置、验证范围及可复核证据。
每次整理提交时，按各仓库当时的 `HEAD` 更新文末的提交范围，历史阶段和验证结果保留原有时间背景。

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

## 首轮回退适配的 Git 提交说明

本节对应首轮回退适配。各仓库 2026-11-16 的提交基线及其后的改动见文末。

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

## 2026-11-16：补齐逐洞配置并修正洞口障碍标注

此前已在 `simulator/config/autonomy.yaml` 补齐东侧、南侧内外、北侧内外五处实测参数，
保留西侧参数、逐洞填写说明和用户已有的坡面启用设置；测量依据见 `MEASURED_PASSAGES.md`。

本次修改：

- `simulator/resource/maps/RMUC2027_V1.0.0.msgpack`：依据场地碰撞 STL 的自由通道、
  门柱及连续坡面截面调整 333 格。清除 283 格通道内误标障碍，恢复 50 格实体侧墙。
  南侧内洞栅格通道由 55 cm 恢复为 75 cm，北侧内洞由 65 cm 恢复为 75 cm。
  原西侧区域和其他局部修改范围外的标签、方向保持不变。
- `simulator/test/test_passage_map.py`：增加完整折叠车身净宽和实体门柱占用回归。
  旧地图先复现两项失败，修正后连同现有集成检查共 12 项通过。
- `docs/MEASURED_PASSAGES.md`：更新地图修正依据、逐洞结果和验证限制。

重新构建 `simulator` 成功，源/安装地图指纹一致。六洞在实际地图上的中心姿态和
前后各 0.9 m 的折叠车体连续扫掠通过；局部双向 A* 的 12 条测试有 8 条通过。
两处内洞的 4 条仍受坡面语义参与后的规划约束影响；离线隔离 SLOPE 标签后通过，
发布地图保留坡面标注。尚未逐洞实跑，不能据此宣称全场自动过洞均已通过。

未调整机器人尺寸、关节限位、折叠目标、5 mm 余量、逐洞物理净宽或导航执行程序。
本次备份及证据分别位于 `backups/hole_semantic_clearance_20261116_200326/` 和
`validation/hole_semantic_clearance_20261116_200326/`，均相对工作区根目录。

可用于后续独立提交的中文说明：

```text
fix(sim): 修正洞口侧墙标注与通道净宽

按实体场地碰撞模型修正洞口及进出口局部障碍格，保留真实门柱。
补齐六洞的实测配置，保留西侧适配和现有安全余量。
增加折叠车身净宽与门柱占用回归，记录地图扫掠及局部规划验证范围。
```

以上为改动记录和提交说明建议，本次没有创建 Git 提交。

## 2026-11-17：在开阔点转向，再接近洞口折叠

触发问题：连续通过西侧洞和南侧外洞时，底盘出西洞后保持 `-π/2`，原规划却按默认世界零度检查下一洞准备点；南洞前约 `(12.97,1.03)` 能容纳对齐车身，但中间转角扫掠被侧墙阻挡。用户要求提前在开阔空间转向，定位精度另行处理。

本次改动均建立在现有回退架构上：

| 文件（相对 LFSentryNav27/nav_executor_omni） | 作用 |
| --- | --- |
| `include/nav_executor_omni/common/trajectory/terrain_plan.hpp` | 区分转向点 `prepare` 和折叠点 `deform`，保存进入航向和统一洞轴；折叠几何预测从实际折叠点开始 |
| `include/nav_executor_omni/common/trajectory/annotated_path.hpp` | 含洞路线保存规划时实际底盘航向，转向前保持该航向 |
| `include/nav_executor_omni/path_planner/trajectory/traversal_annotator.hpp`、`src/path_planner/trajectory/terrain_alignment.cpp` | 从上一动作释放点之后搜索开阔转向点，同时认证完整旋转和正常形态接近扫掠；转向预留一格停靠容差，连续洞继承上一洞航向 |
| `src/common/environment/omni_geometry.cpp` | 洞口接近区独立计算 HOLE 影响范围，将完整车身碰撞提前反映到搜索/平滑代价，避免更近坡面遮蔽接近区墙角 |
| `src/path_planner/path_planner.cpp` | 最终扫掠按转向、折叠、释放点分段，接近阶段使用正常形态，洞内使用折叠形态 |
| `include/nav_executor_omni/common/deformation.hpp`、`src/path_executor/state/terrain_controller.cpp` | 增加 `ALIGNING → APPROACHING`，到折叠点后再进入原 `PREPARING → PASSING → RESTORING`；转向和折叠同点时兼容原流程 |
| `include/nav_executor_omni/path_executor/path_executor.hpp`、`src/path_executor/path_executor.cpp` | 两处分别停车，接近阶段保持洞轴；直通弧长从折叠点映射，持续准备阻挡接入已有堵塞处理 |
| `src/path_executor/hole_blockage.cpp` | 折叠前阻挡可按原策略取消重规划，已走回退轨迹从实际折叠点记录 |
| `test/test_open_turn_waypoint.cpp`、`CMakeLists.txt` | 回归窄点无法旋转、提前开阔点选择、连续洞航向、接近区墙角、形态时序、失去航向/路径/反馈时停车及完整变形握手 |
| `docs/HOLE_TRAVERSAL.md` | 更新阶段、航向来源、搜索范围和失败条件 |

根目录 `demo.md` 更新自动过洞动作顺序，启动命令保持原样。没有修改本次任务开始时的定位配置、模型、语义地图、5 mm 净空余量、六洞实测参数和机械目标，也没有修改 ROS 消息或 Git 暂存区。

验证：`nav_executor_omni` Release 构建通过，三组 CTest 全部通过。实地图原生规划使用同一导航库、模型推导参数和当前语义地图，从 `(9.30,4.697)` 到 `(17.46,1.03)` 获得约 11.11 m、包含两洞的路线；预留停车容差后，下一洞转向点约 `(11.97,1.06)`，到折叠点保留约 1.00 m 正常形态接近段。该坐标对应本次静态快照，运行时会按地图、当前路线和进入航向重新选择。

使用同一真实规划器、RouteTracker、PathExecutor/MPC 和静态比赛地图的理想运动学反馈验证完成连续两洞，两次折叠/恢复均通过，执行进入新增的对齐、接近阶段并到点停车（模拟时间 71.25 s）。该测试不含物理接触、真实机构动作时间或雷达定位误差，不作为物理过洞和实车精度结果。

Gazebo 南侧外洞独立实跑通过：在 `(11.54,1.068)` 附近以 `-π/2` 航向起步，先转到零度，保持正常形态接近约 1.39 m，再停车折叠。仿真 20.699 s 折叠完成、25.177 s 进入实体洞区、29.151 s 整车出洞、35.661 s 恢复、39.911 s 到点停车；全程自动且健康。真实平面目标误差约 7.4 cm。该组临时使用真值定位，只证明当前物理模型与航向/折叠执行链，未验证真实 LIO 的连续两洞过洞精度。原始证据：`truth_south_turn_20261117_155916/result.json`、`trace.jsonl`、`simulation.log`；结束后测试器才主动切回手动并关闭其仿真。

本次独立备份为 `backups/open_turn_waypoint_20261116_213952/source_before.tar.gz`，108 个常规文件已逐一 SHA256 校验；证据位于 `validation/open_turn_waypoint_20261116_213952/`。仿真运动检查临时使用 `localization:=truth` 隔离航向问题，生产入口仍使用原雷达定位配置。首轮仿真受继承的动态库环境影响在渲染初始化退出，之后按原启动脚本的干净环境启动；近洞中间组出生高度不足时出现牵引保护，之后将测试出生高度提高、让模型自然落地，已实际完成开阔点转向与正常形态接近。失败和中间诊断日志均保留。

可用于导航仓库的中文提交说明：

```text
fix(nav): 在开阔点对齐洞轴后接近折叠点

分离转向和折叠停车点，按实际进入航向认证完整旋转扫掠。
连续过洞继承上一洞朝向，正常形态接近下一洞后再折叠。
补齐洞外接近区完整足迹约束，避免坡面影响区遮蔽墙角。
保留定位健康、制动扫掠和折叠恢复握手，增加状态与几何回归。
```

## 2026-11-17：修正南侧外洞折叠前接近段的误标障碍

用户在真实 LIO 长路线测试中完成西洞并对准南侧外洞航向，随后在正常形态接近
阶段停车。日志报告 `(12.43,1.05)` 附近静态足迹冲突，尚未到折叠点就触发
`HOLE CANCEL: blocked before deformation`。实体碰撞 STL 及点云核对确认，
直接拦车格（零起始列 252、行 27）是平台地面误标，不是实际侧墙。

本次操作：

1. 独立归档源/安装地图、测试、两份说明以及定位/模型相关配置，共 9 个文件，
   逐文件 SHA256 校验通过；同时保存三个仓库原工作区及暂存区差异。
2. 在洞前局部 68 个障碍格中，按整格连续支撑和车体高度范围内的三角形/盒体
   检查确认 12 格误标，仅将这些格子的 `1→0`。范围为
   `x=[12.50,12.65]、y=[1.35,1.65] m`，包含上述直接拦车格；方向数组、HOLE、
   SLOPE 标签以及其他障碍格不变。
3. `simulator/test/test_passage_map.py` 增加日志位置的完整正常车身通行回归。
   旧图先复现 1 项失败，修正后连同现有地图/集成检查共 13 项通过。
4. 原生碰撞函数复核正常/折叠车身、相邻航向共 12 组姿态，以及接近段三条
   连续扫掠，全部通过；原六洞实体门柱占用检查继续通过。
5. 重新构建 `simulator` 并核对源/安装地图逐字节一致，更新逐洞说明和指纹。

源地图指纹由 `23ca531814c3915109fbedd44e1a158a62d9fc4a89896eda6073ff900ff62ef3`
更新为 `a42531775470ac6b31f0685e58dec8ab11d2f95d72420e3607540251d62c5b53`。
本次没有调整定位精度、机器人尺寸、关节目标、洞口实测参数、5 mm 净空余量、
碰撞保护和导航执行程序。启动方式保持原样，需重启原仿真/导航以加载新地图；
修正后的完整 LIO 过洞由用户测试，尚未计入实跑通过结果。

备份和验证分别位于 `backups/south_approach_map_fix_20261117_203234/` 与
`validation/south_approach_map_fix_20261117_203234/`，相对工作区根目录。

建议中文提交说明：

```text
fix(sim): 清除南侧外洞接近段的误标障碍

按实体碰撞模型修正洞前 12 格误标平台区域，保留实际侧墙和门柱。
补充日志位置的完整车身回归，验证接近段连续扫掠并同步安装地图。
保持现有定位配置、机器人尺寸和碰撞保护，记录备份及地图指纹。
```

## 2026-11-18：配准质量评估与导航执行暂停反馈

按本轮确认方案，将点云独立信息矩阵在采集时刻转换到底盘参考点，统一旋转/平移尺度；补全失败扫描的残差、重叠、信息谱和支持度，不再把未计算值误报为 inf/0。

主采样保留 0.10 m，支持不足时对同一帧尝试 0.075/0.05 m；原 300 匹配点、重叠、残差和跳变保护保留。等候匹配时刻的底盘 TF 后再消费扫描，健康恢复要求三个不同有效扫描。

在现有 interfaces 包新增执行许可消息，接入集成适配层、底盘真实模式和导航暂停；暂停保留目标、过洞阶段及形态，不再以无进展重复规划。机构超时继续有效，恢复检查停车和实际形态，健康无效时拒绝自动请求，人工接管不自动恢复。

新增诊断与回归，更新 demo.md。5 个相关包构建安装成功，C++ 6 项与 Python 22 项通过，原生模式仲裁复核通过。备份 708 个文件并逐项校验，根目录 demo.md 另存备份。工作区备份/验证目录为 `registration_navigation_fix_20261118_162318`。

实测结果：西侧通过；南侧能够完成折叠并继续前进，但在约 (13.42,1.04) 触发足迹/制动走廊阻塞，退回恢复后绕行，180 秒窗口内未到达目标。该段配准健康持续有效，纵向位姿偏差约 23 cm；LIO 相对运动误差分解约 30 cm。静态几何回放通过，动态/预测层触发格仍需补快照确认。

另发现分辨率相关的两状态求解振荡及原 PosePrior 代价/导数二倍尺度不一致，已保存诊断和下一轮方案；没有把未知问题通过关闭保护或改地图绕过。详见 `docs/REGISTRATION_EXECUTION_ADAPTATION.md` 及工作区验证目录的 `修改与实测报告.md`。

建议中文提交说明：

```text
fix(localization): 统一底盘参考质量评估并接入导航执行暂停

补全配准失败指标，按采集时刻底盘参考评估信息矩阵，增加同帧采样补充。
接入真实执行许可，暂停保留目标和过洞阶段，保留机构超时及显式恢复检查。
增加回归、更新统一配置和启动说明，记录剩余纵向漂移与数值收敛问题。
```

## 2026-11-18：修复洞口静态结构误检与预测停车，并完成自测

修正位姿先验与 GICP 的半二次代价尺度；将实际求解、先验、更新步长与 EMA 移到扫描时刻的底盘参考点，对外 TF 和地图原点不变。支持不足及未收敛扫描均可有界重试细采样，保持原质量与跳变门限。

感知窗口在连续里程计系累积并统一重投影；跟踪状态、协方差、局部形状和历史观测同步修正，避免定位修正直接成为障碍速度。由现有 URDF 碰撞包络、倾角和新鲜关节实测反馈派生正常/折叠感知高度，姿态未确认时使用较大包络；真实运动预测与静止占用保底都保留。增加分层制动拒绝日志和回归，统一 Eigen 库/调用方数据布局。

四个相关包构建安装完成；七项 C++、十五项相关 Python 测试通过。保存的失败扫描仅替换定位节点即可消除入口误障碍；人工障碍回放仍触发制动拒绝。

南侧单洞测试成功：完成折叠、整车出洞、恢复并到达目标。默认出生点全路线也通过西侧和南侧并恢复，但在出洞后前往终点的正常导航阶段，约 132.9 秒因 `lio_discontinuity` 保护停车，未完成终点到达。误差分解显示先发生全局错误累积修正，随后局部 LIO 也发散；该问题仍待处理，不把本轮结果记为完整导航通过。

后续建议：用独立底盘实测速度积分增加跨时间窗创新检查，诊断配准错误对应，再核对局部 IMU 预积分和去畸变。保留现有定位连续性锁存和显式重新使能自动，不放宽保护掩盖偏差。

备份与验证目录：工作区 `backups/south_hole_fix_20261118_204819/`、`validation/south_hole_fix_20261118_204819/`。备份 714 个文件逐项校验，保留已有改动和暂存记录；语义地图、先验、URDF、逐洞实测尺寸、5 mm 余量及驱动参数保持原定义。详见本轮 `修改与自测报告.md` 和 `docs/REGISTRATION_EXECUTION_ADAPTATION.md`。

建议中文提交说明：

```text
fix(navigation): 修复洞口误障碍和预测制动停车

统一底盘参考配准、位姿先验目标与更新平滑，补充非收敛重试。
同步重投影感知窗口和目标历史，接入实测折叠高度与可信运动预测。
补全分层拒绝诊断和回归，验证南侧单洞及默认路线两洞物理通过。
记录出洞后全局修正漂移与 LIO 不连续，完整路线终点验收仍未通过。
```

## 2026-11-18 场外回波排查与仿真雷达过滤

- 对南侧外洞出洞后的失败录包做逐点和连续配准回放。场外兜底平面的回波被匹配到先验场地边缘，场内低位边缘的错配随修正累积继续放大横向偏差。同一组 35 帧在 130.0 s 的横向误差从约 49.5 cm 降到排除场外平面后的 9.9 cm。离线回放借助 Gazebo 真值给回波分组，在线过滤通过传感器可见性实现。
- 在 `simulator/resource/worlds/rmuc_2027_world.sdf` 给场外兜底平面的视觉模型设置独立可见性位，并在 `simulator/simulator/simulation.py` 的 GPU 雷达掩码中排除该位。地面碰撞继续支撑场外模型，实体场地边缘仍可被扫描。
- 南侧近洞起步的 Gazebo LIO 路线经过外洞、恢复并到达原目标 `(17.09, 2.05)`，实际终点误差约 8.5 cm。边缘静态测试的 50 帧中，场外底面回波计数为 0 且实体边缘回波仍存在。17 项相关测试通过。完整默认出生点路线的历史结果仍见上一节。

排查与验证资料位于工作区 `validation/global_registration_drift_20261118/` 和
`validation/ground_plane_lidar_filter_20261118/`，相关备份位于 `backups/ground_plane_lidar_filter_20261118/`。

## 2026-11-20 南侧内洞绕行排查

- 当前地图中的南侧内外洞都有 `HOLE` 标注，折叠车体沿各自洞轴的局部扫掠通过。给内洞两侧互换起终点，完整规划均绕经外洞。
- 西侧接近坡道的规划车身方向相对洞轴偏约 8°，车角与侧墙占用格相交。在内洞入口附近，按全车身扩展的低净空区覆盖到了坡面，派生方向图中的 `SLOPE` 和 `HOLE` 相邻，普通搜索拒绝该连接。两侧内洞分别需要检查坡道接近、地形衔接和折叠动作窗口。
- 全段折叠车体离线扫掠在南侧找到 `Y=2.025 m` 的候选控制线。实测洞中心线 `Y≈2.044 m` 延伸到整段坡道时触碰占用格。

复核路线、逐格数据和扫掠结果位于工作区 `validation/south_inner_passage_audit_20261120/`。

## 2026-11-22 核对南北对称标注并接入内洞通行模板

对照场地碰撞 STL，南北内洞净宽均约 0.793 m，对应坡道截面均约 0.800 m。
将南侧地图旋转 180° 对齐后，北侧东坡多出一排障碍标注，最窄处只有 0.600 m，
南侧对应位置为 0.650 m。把北侧零起始行 273、列 288～296 的 9 格按核实的坡面和平地修正，
其中 6 格恢复为坡面、3 格恢复为平地。两侧折叠车体沿各自控制线的全段双向扫掠均通过。

- `LFSim27/simulator/config/autonomy.yaml` 中两处内洞共用 `navigation.hole.ramp_passage` 模板。逐洞保留实测坐标、朝向和横向偏移，控制线为南侧 `Y=2.025 m`、北侧 `Y=13.975 m`。测试得到计入航向容差后的横向余量为两侧各约 4.5 mm，模板采用 4 mm。反向通行交换进出站点，继续跟踪同一条控制线。
- `LFSentryNav27/nav_executor_omni/src/path_planner/ramp_passage.cpp` 在普通规划上层生成内洞候选。候选沿用原坡面通行方向限制、动态占用和整车扫掠检查，将坡道与低净空洞口作为一段连续折叠通行。接近和驶离路线继续通过原规划器生成。候选与普通路线按行驶、对准、折叠和恢复的估算时间比较，普通 A* 的邻接、代价和地形策略延续原有实现。
- `path_executor.cpp` 和速度剖面接入固定控制线与折叠、恢复停车点。内洞先纠正横移再前进，沿用反馈握手和占用保护。候选不可用时交回普通规划。
- 已重新构建安装 `nav_executor_omni` 与 `simulator`。Gazebo 真值定位下南北内洞各两个方向均完成折叠、穿洞、恢复和到达，南侧默认 LIO 定位另完成一次。12 条离线规划用例和 19 项回归通过；外洞、西侧洞、东侧洞和平地用例与原规划输出一致。

地图最新指纹为 `4cee7733287f0c5e228e8ef57fa9e649f2bf6e20884afb14130d599e47c1a27c`，源与安装地图一致。
对称性复核、正式实现的验证和备份分别位于工作区
`validation/inner_passage_symmetry_audit_20261122/`、`validation/inner_passage_template_20261122_150112/`
和 `backups/inner_passage_template_20261122_150112/`。逐洞尺寸和配置见 [逐洞配置与测量依据](MEASURED_PASSAGES.md)。

## 自 2026-11-16 最近提交起的改动范围

三个子目录各自是 Git 仓库，以下以各自本地 `HEAD` 为基线。此次范围从补齐逐洞配置开始，
覆盖 11 月 17 日的开阔点转向和外洞标注修正、11 月 18 日的配准与执行适配，以及 11 月 22 日的内洞通行。

| 仓库 | 提交基线 | 本次提交内容 |
| --- | --- | --- |
| `LFSentryCommon27` | `9c30868` | 在现有 `interfaces` 中新增 `NavigationExecutionStatus`，在 `NavExecutorDiag` 中补充 `CYCLE_EXECUTION_PAUSED` |
| `LFSentryNav27` | `e57f99` | 开阔点转向及航向保持、执行暂停、底盘参考 GICP 与质量门禁、感知窗口重投影与预测、南北内洞候选及对中控制和相关回归 |
| `LFSim27` | `88f3bcc` | 六洞配置、语义地图、场外回波屏蔽、健康与执行许可集成、内洞共用模板和持续修改日志 |

当前地图相对 `LFSim27` 提交基线累计有 354 格地形标签和 78 格方向值不同，包含历次局部修正。
上述提交范围按三个仓库分别选取源码、配置、地图、测试和说明；工作区备份、运行日志、构建产物、
Python 缓存及旧的本地 `sdformat_tools/` 副本留在本地。

## 2026-11-23 场地接触面与物理步长提速

- 新增 [`rmuc_2027_optimized_world.sdf`](../simulator/resource/worlds/rmuc_2027_optimized_world.sdf)。在两块普通地面上以 SDF 盒体替换约 6.52 m² 的碰撞面。盒体沿用约 1.5° 的场地倾角，顶面与原网格的最大偏差约 0.85 mm。裁出的剩余三角面保存到 `rmuc_2027_collision_panels.stl`。逐片核对了六处洞口和进出坡段的碰撞网格，视觉和雷达使用完整场地 STL。
- 首轮盒体延伸到挡墙脚下，机器人顶住挡墙时比网格场景多横移约 0.39 m。给挡墙留出原网格接触区后，机器人可以往返跨过新旧地面接缝，同一挡墙测试的停车位置偏差小于 1 mm。
- 相同底盘指令下，无界面往返测试的行驶 RTF 为第二版网格 `1 ms` 时约 `0.114`、盒体场景 `1 ms` 时约 `0.112`、盒体场景 `1.5 ms` 时约 `0.155`、盒体场景 `2 ms` 时约 `0.208`。测试关闭雷达和 IMU，以隔离物理计算开销。观察到的提速主要来自增大物理步长。
- 一键脚本新增 `./start_sim.sh --optimized`。已构建安装 `simulator`，并通过安装后的场景检查 LIO 导航就绪和运行中的实际物理步长。
- 采用 `2 ms` 的优化场景通过北侧内洞真值定位和南侧内洞 LIO 实跑。两条路线均完成折叠、穿越、恢复和停稳到点。南侧首次回归在测试脚本的 360 秒墙钟时限内只走到出洞段，延长验证观察窗口后用安装目录的场景复跑通过。

验证数据和可复跑脚本位于工作区 `validation/rmuc2027_primitive_collision_20261123/`。

## 2026-11-25 坡前转向碰撞保护与恢复

- 上次路线在约 `(16.38, 12.00)` 开始对准坡向时，机身扫掠触及地图占用格，执行保持停车直至超时。原始 STL 和简化碰撞模型均显示该处台阶西边缘到 `x≈16.752 m`。在 5 cm 的语义地图上补标第 335 列、第 233–241 行共 9 格障碍，方向数据和各洞口标注保持原值。
- `terrain_alignment.cpp` 优先沿坡前来路寻找可原地转向的位置，搜索下界为上一个地形动作的释放点或路线起点。转向检查整车扫掠，并预留 5 cm 转向净空及一格停车偏差。转向后的进坡连接仍须通过原尺寸整车检查。
- `path_executor.cpp` 和 `slope_turn.cpp` 在旋转前及旋转期间用实测位姿和当前障碍图检查剩余扫掠。持续受阻且整车停稳后，只有来路和终点均通过检查才允许按原航向以最多 `0.12 m/s` 后退。仍会逐周期检查指令及制动距离。退到安全位置并停稳后，任务管理器保留目标并重规划，在 15 秒内跳过原转向点附近。后方受阻时保持停车。进入坡道继续要求底盘及大 Yaw 反馈均已对准。

重新构建 `nav_executor_omni` 和 `simulator`，5 项 C++ 和 15 项 Python 回归通过。C++ 障碍注入覆盖了停稳后退、发起重规划和后方无净空时保持停车。首次 LIO 实跑重现了底盘刹停多滑约 6 cm，实时检查抑制转向并成功后退重规划，随后在规划端加上停车余量。

使用优化场景和 LIO，从原起点 `(15.59, 4.72)` 复跑到 `(24.76, 10.15)`。实测在 `(16.39, 11.00)` 附近完成对准，原停车点通过，日志确认整车离开坡段。后续成功折叠进入东侧洞口，但在 `(18.780, 13.250)` 停车，位姿比洞轴偏东约 9.3 cm，折叠包络扫到静态格 `(381, 261)`。停稳后仍无满足约束的折叠退路，本次路线未到终点。该障碍格在改前、改后均为障碍。

地图指纹为 `e7f77f94511b0be15f7058f9cb16e1c53eb85813fe4dd0434f5f557aeccba8d2`。备份和验证分别保存在工作区 `backups/slope_open_turn_20261125_ijHlts/`、`validation/slope_open_turn_20261125_6O65so/`。

## 2026-11-28 南北内洞在开阔处提前对中

- `terrain_alignment.cpp` 沿洞前路线寻找普通地面候选点，校验原地转向、横移到内洞控制线、沿轴到折叠点三段整车扫掠。横移额外预留一个地图格。只对带内洞坡道模板的通行段启用，沿用原实测洞轴、语义地图和折叠点。
- `path_executor.cpp` 在洞外先对准航向，再以正常形态横移对中。横向偏差在现有 ±4 mm 范围内且横向速度足够低时，才沿轴低速走向折叠点。途中超出范围就暂停向前，按实时占用和制动扫掠检查横移。
- `terrain_controller.cpp` 在折叠点再次校验实测位置、航向和停稳状态，满足折叠条件后继续使用原反馈握手。新增的回归覆盖对中点搜索、横偏时禁止驶离对中点和横偏时禁止折叠。

已构建安装 `nav_executor_omni`，5 项 C++ 和 15 项 Python 回归通过。北侧内洞以约 10 cm 初始横向偏差及约 90° 航向误差起步，真值定位下约 2 mm 横向误差时放行，完成折叠、穿洞、恢复和到点。南侧以约 8 cm 初始偏差起步，LIO 下完成开阔点对中和折叠。两次南侧试跑中，一次穿至洞口中心时测试限时结束，另一次在折叠后的坡面实际偏北约 4.7 cm，触发 `(265,47)` 静态占用保护。洞外对中阶段已验证，折叠后坡面的横向偏移仍需独立验证与处理。

北侧同起点的 LIO 复测在约 2 mm 横向偏差时放行，并确认整车已出洞、开始恢复。测试限时在恢复反馈确认前结束。

备份和验证数据分别位于工作区 `backups/open_hole_center_20261128_TTJRSw/` 和 `validation/open_hole_center_20261128_OShtlk/`。

## 2026-11-28 外洞使用洞外对中

- 将洞外对中扩展到能按实测洞轴直线通行的普通洞口。规划检查开阔点转向、横移回中、沿轴到折叠点和折叠后的通行包络。点位不足时，只有现有折叠位置本身满足开阔点检查，才可在同一站点先对中再折叠。
- 普通洞口洞外的横向放行容差最高为 ±2 cm，并在选折叠位姿时校验这一余量。内洞坡道模板沿用原控制线及 ±4 mm 门限。两类洞口折叠后继续使用各自原有的直线通行纠偏、净空限速与完整制动检查。

已构建并安装 `nav_executor_omni`，5 项 C++ 与 15 项 Python 回归通过。南北外洞均通过 Gazebo 真值定位与 LIO 实跑，各次均完成洞外对中、折叠、穿洞、恢复和到点。日志确认对中后仍正常启动原直线过洞控制器。北侧内洞以偏离控制线约 10 cm 起步，真值定位回归也完成全流程。

验证数据和备份分别位于工作区 `validation/outer_hole_center_20261128_EFJE2q/` 和 `backups/outer_hole_center_20261128_gpIg2i/`。

## 2026-11-28 修复西侧洞口路线被洞外对中检查拒绝

- 用户仿真日志中，目标 #1、#4、#5、#7 均在西侧洞口准备段被拒。以目标 #7 为例，规划找到 147 个符合整车旋转检查的候选点，但新增的独立对中点及沿轴接近检查拒绝了这些候选。搜索在来路较长时跳过了折叠点本身，即使同一开阔站点可以先对中再折叠，也没有尝试。
- 优先检查独立对中点，然后检查同站对中与折叠。普通洞口在两种方案均不可用时，重新按原流程选择折叠点、恢复点和安全转向点，并继续使用原有的行驶中纠偏。内洞坡道模板保留原有的对中与整车扫掠条件。
- 重新构建并安装 `nav_executor_omni`，5 项 C++ 回归通过，其中覆盖同站对中及原接近路线的备选分支。Gazebo + LIO 使用原场景复核 4 个目标，均已接受路线。另用优化世界完整复跑西侧目标 `(9.28, 1.15)`，完成同站对中、折叠、穿洞、恢复和到点，终点真值位置误差约 8.1 cm。

备份和验证数据分别位于工作区 `backups/hole_plan_regression_20261128_I5lRC9/` 和 `validation/hole_plan_regression_20261128_f0zSVU/`。

## 2026-11-28 缩短对中后到折叠点的接近耗时

- 用户记录中，北侧内洞在 20:00:38 对中完成后，到 20:04:41 才走到折叠点。接近阶段将 ±4 mm 的停稳对中条件逐周期用于前进许可，微小横偏及横向速度使底盘反复停车，叠加较低仿真实时率后等待约 4 分 03 秒。
- `path_executor.cpp` 在正常形态的接近阶段，用实时障碍图检查前方最多 0.25 m 的整车通道。净空足够时允许最多 2 cm 的接近偏差，根据横偏及横向运动的预测偏差连续降低前进速度，同时持续横移纠偏。前进上限使用现有配置的 0.20 m/s。到折叠点前 0.15 m 逐渐收紧纠偏范围，在折叠站继续要求原有停稳、航向及 ±4 mm 条件。
- 新增 `test_hole_approach.cpp`，覆盖小偏差下同时前进和纠偏、偏差过大暂停前进、占用阻挡停止，以及折叠前严格对中条件。6 项 C++ 和 15 项 Python 回归通过。
- 使用标准场景、相同起点 `(16.05, 14.07)`、相同目标 `(11.65, 13.975)` 和 LIO 做修改前后对照。对中完成到折叠站的仿真时间从 52.282 s 降至 13.049 s，现实耗时从 320.826 s 降至 83.062 s，分别减少约 75.0% 和 74.1%。两次均成功到折叠站并完成折叠反馈，接近段未触发碰撞保护。接近过程中真值横向误差的 95 分位分别约 13.4 mm、13.1 mm。本次实跑验证到折叠完成。

备份位于工作区 `backups/upright_approach_20261128_KCyi4Q/`。复跑脚本、完整日志、位姿与指令记录、耗时对比见 `validation/upright_approach_20261128_QHaLtl/`。

## 2026-11-29 内外洞统一横向纠偏策略的对照试验

- 在独立源码副本和安装目录中，将内洞折叠通行增益从 8.0 调为外洞的 2.0，同时采用外洞按剩余侧向净空缩放前进速度的策略。洞外对中、原内洞模板、折叠反馈以及整车指令和制动扫掠检查继续生效。正式导航源码和安装库指纹与试验前一致。
- 使用优化场景逐项运行真值定位测试。统一策略在北侧东→西、南侧西→东的进坡段触发静态占用保护，折叠期间最大真值横偏约 2.30 cm、2.31 cm，均保持折叠停车。原内洞策略以相同起点和目标复核这两个方向，均完成穿洞、恢复和到点，未触发保护，折叠通行分别耗时约 27.55 s、27.57 s 仿真时间。
- 统一策略的北侧西→东、南侧东→西均完成全流程，折叠通行分别约 16.78 s、16.87 s，说明统一策略的通行表现随方向变化。本轮同时改变了纠偏增益和前进限速策略，单独调整增益的效果仍需单因素对照。
- 首轮并行 LIO 试验中，统一策略的两个方向也触发了占用保护。原策略的两项对照因健康状态及反馈时间检查退出自动模式，记为无效完整通行对照。主要结论取自后续逐项运行的真值定位测试。实体接触状态未单独录制，日志确认的是占用保护停车。

完整报告、代码差异、构建产物、真值及定位位姿、底盘指令和日志位于工作区 `validation/unified_lateral_20261129_YyfkaE/`。本次为试验，正式通行策略沿用试验前版本。

## 2026-11-29 折叠点最终对中与平坡分段控制

用户要求在折叠点完成最终对中，折叠后到坡段之前不再反复按位置误差横移，到坡面再恢复实时对中。本次在正式导航中接入以下流程，替代 11 月 28 日提前停稳对中后再接近折叠点的流程。

- `terrain_alignment.cpp` 优先检查折叠点是否同时满足整车转向和对中包络。能满足时合并站点；不能满足时保留来路开阔处的航向调整站，最终停稳对中仍在折叠点完成。原有安全接近方案继续作为备选，不强制在狭窄位置转向。
- `terrain_controller.cpp` 解除提前航向调整站的横向位置放行条件。折叠站仍须停稳、航向达标、满足原横向误差门限、正常形态净空可用，才能发出折叠命令；折叠和恢复仍须新鲜的 `BLOCKED → READY` 反馈。
- `path_executor.cpp` 对已认证的洞口接近段采用朝折叠点连续接近的指令，逐条检查完整足迹和制动扫掠，可降低前进分量或只横移以避开侧墙。额外检查前方最多 0.25 m 的接近通道，附加侧滑余量取 `min(2 × 原净空参数, 栅格分辨率)`，当前为 1 cm；净空不足时先降低横偏，避免到墙角才制动。接近过程中不套用最终 ±4 mm 停稳门限，达到折叠站后再严格对中。未获得这种认证的普通路线保留原 MPC 流程。
- 折叠后、接触坡段或洞口前的平地段保持洞轴航向，取消横向位置反馈及内洞 ±4 mm 的前进缩放。保留横向速度 PI 抑制，积分时间取现有 `tau_vy`，侧向输出继续受原速度上限约束。这一阶段可以存在侧向抗滑指令，不再追逐毫米级位置误差。
- 折叠车体包络加上一个栅格及速度/驱动滞后的前视距离接触语义 `SLOPE` 或 `HOLE` 实体区域时，启用内洞/外洞各自的位置对中及净空限速。内洞继续使用原位置增益和 ±4 mm 前进缩放，并按 `位置误差 + tau_vy × 实测横向速度` 预判侧滑，增加速度阻尼，避免朝中线运动时仍继续加速横移。外洞的位置控制保持原式。切换保持至出洞，坡顶短平地不反复关闭纠偏。触发依据是语义地图与实时位姿，不是新增 IMU 阈值。
- 本次未改洞口实测宽高、车体尺寸、机械折叠姿态、地图标注或定位算法。原整车碰撞、动态障碍和完整制动扫掠继续生效；现有启动入口和配置文件保持。

自测中发现四项问题。完全关闭平地横向控制的试验，在南侧西→东的语义坡段之前已侧滑约 2.34 cm 并保护停车，因此加入上述速度抑制。另一个带约 90° 初始航向误差的 LIO 案例在提前转向后，原 MPC 的未来轨迹撞入侧墙约束并取消洞口路线，因而将已认证接近段改为带前视净空余量的连续接近。附加一整格余量的中间版本会拒绝本来可通行的约 65 cm 语义通道，已改为上述按原净空参数计算的余量，并新增窄通道回归。该案例另暴露坡段估计横偏变号时仍有持续侧滑、横向命令来不及反向的问题，故为内洞坡段加入上述实测速度阻尼。各轮验证范围和结果见验证报告。

最终版本通过 6 项 C++ 及 15 项地图/仿真接口检查。相同安装库的南北内洞双向真值、北侧约 90° 初始航向误差的 LIO 长接近路线、北侧外洞真值共 6 次完整实跑，均完成穿洞、恢复和到点，碰撞保护日志为零，未取消洞口路线。内洞双向真值折叠通行约 18.40–25.61 s，北侧 LIO 约 33.95 s，外洞约 13.95 s，均为仿真时间。内洞真值最大折叠横偏约 15.7–17.2 mm，LIO 案例约 20.4 mm。平地接近坡段/洞口的阶段不再按毫米级位置误差启停；上述 LIO 实跑的定位算法和参数保持原配置。

完整结果、测试判据、源码与实际安装库指纹见工作区 `validation/fold_station_control_20261129_GM5gfs/REPORT.md`。未用中间版本的成功结果替代最终版本回归；各失败或主动中断的诊断试验也保留在同目录。

独立备份为工作区 `backups/fold_station_control_20261129_CaCS5S/`，归档校验通过。测试脚本、试验失败记录、完整日志、轨迹与当前增量差异保存在上述验证目录。本次不自动创建 Git 提交。
