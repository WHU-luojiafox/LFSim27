# 导航仓库版本移植记录（2026-11-13）

按用户选择：回退导航执行与过洞逻辑，保留本工程现有雷达建图、定位及仿真接口。

2026-11-14 经用户单独授权，补回规划与过洞区域的包络一致性修复。
11-14 阶段以 `78dff99` 为基础，保留该修复和原有仿真适配，当时洞内仍跟随实测大 Yaw。
修复只涉及 `omni_geometry.cpp`、几何回归测试及其 CMake 注册，模型、地图、限位和折叠姿态未作调整。
记录位于 `/home/luojiafox/lfsentry_ws26/validation/hole_envelope_consistency_20261114_144200/`。

同日另修正西侧洞口的实体侧墙标注，并在 `autonomy.yaml` 的
`navigation.hole.tunnels.west_low_passage` 启用实际净宽 `0.800 m`、长度 `0.360 m`、
净高 `0.250 m` 及测得的位置、方向约束。5 cm 栅格保守保留 75 cm 通行带。
该项修改地图、场景配置、回归测试和文档，沿用现有 tunnel 几何检查，不改变回退执行器。
检查及恢复材料位于 `/home/luojiafox/lfsentry_ws26/validation/hole_width_fix_20261114_152848/`。

2026-11-15 按用户授权，在上述基础上修正当前四轴模型的洞轴导向、贴边恢复、
自体点过滤和定位健康接口。当前版本已包含这些本地适配，并非逐字节的纯回退执行器。
跨仓库操作、文件和验证结果统一记录在 [回退后修改记录](POST_ROLLBACK_CHANGELOG.md)。
当前西侧洞口近洞/长路线两组全程自动验证均通过，真实终点误差约 10.8/7.3 cm；定位精度波动和其他工况限制见该记录。

## 来源与范围

- 导航：[WHU-luojiafox/LFSentryNav27](https://github.com/WHU-luojiafox/LFSentryNav27/tree/78dff996f7be35738c7d9948063f64506ba339c7)，`main`，固定提交 `78dff996f7be35738c7d9948063f64506ba339c7`。
- 公共接口：[WHU-luojiafox/LFSentryCommon27](https://github.com/WHU-luojiafox/LFSentryCommon27/tree/a5ff70951c7745d9e3ae446210ea96493f143589)，固定提交 `a5ff70951c7745d9e3ae446210ea96493f143589`。
- 本地导航原 HEAD 为 `dd80416`。TaskManager、A*、MINCO、MPC 等主体原本已与远端一致，实际差异主要来自后来增加的仿真和建图适配。
- 2026-11-13 移植完成时，`nav_executor_omni` 的远端 100 个文件中，97 个逐字节一致。仅 `CMakeLists.txt`、`nav_executor_omni_node.hpp/.cpp` 保留默认 Release 构建、ROS 仿真时钟及反馈采样适配；11-14 另加入上述几何一致性修复。
- 公共仓库的 29 个消息文件原本就逐字节一致，沿用现有消息包；额外服务、包边界和录包能力保留。
- 未修改 Git 远端、分支和提交历史。移植落实在工作区文件，后续更新应按上述固定提交核对。

## 实际改动

以下路径以 `LF_Simulation/` 为根：

| 文件 | 作用与变化 |
|---|---|
| `LFSentryNav27/nav_executor_omni/src/path_executor/path_executor.cpp` | 恢复仓库执行逻辑：过洞时按实测大 Yaw 朝向控制底盘，撤销后来用路径朝向替代的分支。 |
| `LFSentryNav27/nav_executor_omni/include/nav_executor_omni/common/omni_config.hpp` | 恢复仓库配置结构，移除后加的 `lock_big_yaw_when_folded`。 |
| `LFSentryNav27/nav_executor_omni/src/nav_executor_omni_init.cpp` | 恢复对应参数声明与初始化。 |
| `LFSentryNav27/nav_executor_omni/src/common/environment/omni_geometry.cpp` | 11-13 恢复仓库逻辑；11-14 修复入口包络不一致，按完整车体覆盖的 HOLE 区域选择折叠形态及洞口方向。 |
| `LFSentryNav27/nav_executor_omni/config/navigation.yaml` | 恢复仓库统一导航配置；实际机器人尺寸、速度、洞高仍由仿真入口追加覆盖。 |
| `LFSentryNav27/nav_executor_omni/CMakeLists.txt` | 保留默认 Release 构建适配；11-14 恢复几何一致性回归测试注册。 |
| `LFSentryNav27/nav_executor_omni/test/test_hole_terrain_geometry.cpp` | 11-14 恢复并扩展，覆盖坡面邻接洞口、完整车体碰撞、净高不足和普通平地。 |
| `LFSim27/simulator/simulator/integration.py` | 停止传入已撤销的 `omni.hole.lock_big_yaw_when_folded` 参数。 |
| `LFSim27/docs/NAVIGATION_INTEGRATION.md`、`demo.md`、`README.md`、本文 | 标明版本来源、保留适配和过洞限制，更新实际地图接入状态。 |

保留原模型、网格与碰撞、关节限位、折叠/恢复姿态、虚拟 IMU、雷达、方向摩擦、坡面助力、原生 C++ 驱动、控制仲裁、TF 职责、地图文件和健康检查。
`map_server`、`odom_localizer`、`small_glim` 和公共包的现有功能保留；没有覆盖掉实时建图、地图保存或定位/感知状态接口。

## 启动

从 `LF_Simulation/` 运行原入口：

```bash
./start_sim.sh --integrated
# 需要实时累计建图时：
./start_sim.sh --mapping
```

构建完成后可加 `--no-build`。配置入口仍是 `LFSim27/simulator/config/autonomy.yaml`。
普通集成模式默认手动，键盘 `A` 选择自动后发送 `/decision/nav_goal`；`F/R` 手动折叠/恢复接口不变。

`--hole` 比赛场地演示入口保留。11-13 的纯回退版本曾在坡面紧邻洞口时误用正常车高封闭入口，
对应 C++ 诊断会报告 `slope adjacency incorrectly blocks a folded HOLE approach`。
11-14 修复后该回归通过，当前补标地图中入口中线的六个误封采样点均由规划代价 255 恢复为 0。
完整比赛场地验证以本次 `hole_envelope_consistency_20261114_144200/runtime_result.json` 为准，历史通过记录不替代当前版本验证。

11-14 本次真实 LIO 仿真已接受过洞路线，仿真真值确认机器人先在洞外折叠、实际穿过选定洞区、
整车出洞后恢复，详见 `physical_traversal_validation.json`。但终点估计位置与真值相差约 0.340 m，
真值到目标误差约 0.352 m，未通过 0.20 m 的到点验收；`runtime_result.json` 保留 `passed: false`。
因此，本次包络一致性、规划及折叠穿洞恢复验证通过，完整定位到点精度仍需单独排查。

## 验证与恢复

完整构建：19 个包通过；模型几何、关节外参、过洞配置、点云预处理和地图读写共 14 项 Python 检查通过。

隔离物理洞口：使用当前新版四轴模型、生产 `autonomy_sim.launch.py` 与仓库导航执行逻辑，自动折叠、真实穿洞、整车出洞恢复、到点停车通过；形态反馈覆盖 3/4，执行状态覆盖 2/3/4/5，终点物理误差约 0.069 m，恢复四轴误差均在原容差内。
此项使用 `localization:=truth` 隔离导航逻辑。先前同一小场景的 LIO 尝试因全局点云配准失效而停车，不能计为雷达导航通过。

完整比赛场地：真实 LIO、持续全局配准、语义地图和局部感知就绪；自动导航到普通目标并停车通过，实际位移约 0.524 m，地图定位误差约 0.077 m，物理终点误差约 0.079 m。
实时建图累计 3255 点，检查点保存、结束建图和场地坐标 PCD 导出通过，导出坐标变换与 SHA-256 校验通过；结束建图后定位和导航就绪状态继续有效。
详情见本次验证目录的 `rmuc_result.json`；测试使用隔离 ROS Domain 127，不占用日常 Domain 0。
验证脚本首次将 `slam_odom` 坐标误当成 `map` 目标，导航按边界检查拒绝该目标。脚本已改为通过 TF 获取场地坐标后重新验证，生产代码没有因此修改；错误尝试单独保留在 `observer_frame_correction/`。

移植前后校验确认，模型、仿真驱动、配置与地图、公共接口以及定位/建图三个包中共 457 个受保护文件保持原内容。

- 验证目录：`/home/luojiafox/lfsentry_ws26/validation/nav_rollback_migration_20261113_173755/`。
- 备份：`/home/luojiafox/lfsentry_ws26/backups/nav_rollback_migration_20261113_173755/`。
- 备份含 `source_before.tar.gz`、`sha256_manifest.json` 和三个工程的原 Git 状态、工作区差异及暂存区差异；归档内 3279 个常规文件已逐一校验 SHA-256。

恢复前先停止仿真，按改动清单从归档中恢复相应文件；本次撤出的测试也在归档中。恢复后在工作区根目录运行 `./tools/build_lfsim27.sh`。
归档还包含各项目原 `.git` 元数据，整目录恢复时应先确认没有后续新改动，避免覆盖新的工作。
