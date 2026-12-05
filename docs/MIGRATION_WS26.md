# 2026-10-19 迁入 lfsentry_ws26

后续已将三个工程集中到 `src/LF_Simulation/`，当前入口见 [LF_Simulation](../../README.md)。以下为集中目录前的迁移记录。

后续开发工作区：`/home/luojiafox/lfsentry_ws26`。

从 `/home/luojiafox/lfsentry_ws27/src` 复制以下三个完整源码目录（含各自 Git 元数据和未提交修改）：

- `LFSim27`
- `LFSentryNav27`
- `LFSentryCommon27`

复制后已用 rsync 内容校验确认一致。各目录根部的旧 `build/install/log` 不作为可执行产物迁入，避免绝对路径失效；这些内容保存在完整源码快照里。原 ws27 保留，ws26 原有自瞄、LFSim26 和其他项目均保留。

快照位于工作区 `backups/lfsim27_migration_20261019_200130/ws27_sources.tar.gz`，压缩包内 3439 个普通文件已逐项核对，SHA-256 与清单保存在同目录 `manifest.json`。

ws26 已有 `LFSim26/src/sdformat_tools`。新副本 `LFSim27/sdformat_tools` 添加 `COLCON_IGNORE`，构建继续使用原有工具包，避免两份同名包同时被发现。其他现有工程还有独立的同名包，因此仿真构建入口显式限定源码范围，不修改其他工程的发现规则。

构建与启动：

```zsh
cd /home/luojiafox/lfsentry_ws26
./tools/build_lfsim27.sh
source install/setup.zsh
export ROS_LOCALHOST_ONLY=1
ros2 launch simulator hole_demo.launch.py
```

构建脚本从干净的 Humble 环境构建全部 19 个仿真及依赖包，可追加 `--cmake-args` 等 colcon 参数。既有自瞄构建产物保留。VS Code 工作区文件为根目录 `LFSim27.code-workspace`，打开后终端默认位于 ws26，并避免误用原 `.vscode/settings.json` 的自瞄 CMake 目录。

迁移后验证：19 个包首次构建成功（约 92 秒），原命令增量构建仍全部成功（约 1.15 秒）。
`simulator`、`gz_base` 和 `nav_executor_omni` 的包前缀均为 ws26 下的安装目录。
无界面 `hole_demo` 的 `smoke_hole.py` 通过，日志确认机构恢复且进入 `FIXED hold`；测试后已关闭验证进程。
日志位于工作区 `validation/lfsim27_migration_20261019/`。原有 `.vscode/settings.json` 已与迁移前副本核对一致。
