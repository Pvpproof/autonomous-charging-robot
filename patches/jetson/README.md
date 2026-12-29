# Jetson 机械臂与视觉增量 · 2026-12-29

[中文使用指南](../../docs/HOW_TO_USE.md) · [English](#english) · [文件校验清单](manifest.json)

当前面板在 [src/charging_robot](../../src/charging_robot/)。本目录保留机械臂和视觉程序相对于 [2026-11-09 原件](../../robot_originals/) 的变更，沿用原车目录结构。单独复制这个目录会缺少原有模块、模型和标定。原件恢复工具只恢复 11 月版本。

## 离线核对与组装

在仓库根目录运行。第一条只读校验，第二条将原件和增量组合到一个**不存在的新目录**。两条命令都不会连接设备、启动 ROS 或覆盖原安装。

```bash
/usr/bin/python3 patches/jetson/prepare.py
/usr/bin/python3 patches/jetson/prepare.py --output ../charging-review
```

程序逐项检查 599 个原件、27 个替换文件和 20 个新增文件，最终得到 619 个文件。清单中的 `baseline` 为原件的 SHA-256，新文件为 `null`。公开版把相机序列号移到本机环境，并统一了三个源文件的空白字符。公开候选还补了原位 ICP 锁定后的读取复核，仅经离线测试，见[差异说明](../../docs/VALIDATION.md#panel-1229)。

| 找什么 | 看哪里 |
| --- | --- |
| 面板确认、底盘占用和退枪回位 | [面板入口](../../src/charging_robot/ui/arm_tools_ui.py) · [本轮授权](nova2_tools/panel_steps.py) · [停车反馈](../../src/charging_robot/arm/view_base.py) |
| test 启动、切换视觉和清理 | [charge_robot.sh](nova2_tools/charge_robot.sh) |
| 观察方向、选步、停稳后重测 | [扫描判断](nova2_tools/view_scan.py) · [路线](nova2_tools/view_path.py) · [执行与复核](nova2_tools/view_trial.py) |
| ICP 轮廓、初始角和连续测量 | [检测](charging_socket_vision/test_vision_1217/socket_pose.py) · [平边校正](charging_socket_vision/test_vision_1217/flat_seed.py) · [稳定取值](nova2_tools/stable_pose_selection.py) |
| V3 七孔跟踪和重新检测 | [live_core.py](charging_socket_vision/pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3/live_core.py) · [run_live.py](charging_socket_vision/pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3/run_live.py) |

## 现场集成的前提

- 此增量沿用同一台机器的 `/home/nvidia` 布局。机械臂和视觉源码分别位于 `nova2_tools/`、`charging_socket_vision/`。工作台仓库根目录应为 `/home/nvidia/charging_navigation`，包括根目录的 `arm_approval.py`、`view_base.py`、`json_file.py` 及 `src/`。面板与增量需配套使用。仅组装源码不会创建命令链接、安装驱动或构建工作空间。
- 工具入口由 `CHARGING_DOCKING_COMMAND` 指向审核过的 `charge_robot.sh`，默认使用 `~/bin/charge_robot`。需要同一用户的图形会话、独立终端、ROS 2 Humble、分包安装的 Nova2 工作空间和[原车依赖](../../robot_originals/ENVIRONMENT.md)。机械臂使用本机 ROS 域 67。
- 在启动面板的本机环境配置 `CHARGING_CAMERA_SERIAL`，值必须来自与现有手眼标定配对的相机。未设置或设备不匹配时拒绝扫描。设备身份、内参、模板、Home、枪头几何和手眼标定均要分别核对。
- **联动 TEST** 首次确认允许最多一次观察移动、ICP 预对准和 V3 枪头预备。原位锁稳就跳过靠近。若需换位，选定一条路线后只复核这条路线。移动中保留近物、深度和反馈检查。停稳后最多等 20 秒，七帧实测一致后用新测量复核并规划。75 mm 插入在面板单独确认。
- **独立 TEST** 在没有底盘连接时保留终端分段确认，不自动靠近。**仅固定扫描** 需单独确认移动，停稳后最多观察 10 秒，结束后不接入对准或插入。Home 和底盘返程分别发起。[测量与授权条件](../../docs/ARCHITECTURE.md#vision)

- 相机视野下方的枪头和支架存在盲区。插入程序核对关节位置，无法证明接触力、锁止或电气连接。现场使用需独立核实净空和急停条件。底盘停止按钮仅控制底盘。

## English

This overlay updates the November 9 originals for the December 29 panel. From the repository root, use the two commands above to verify inputs and optionally assemble a **new** offline directory. The 599 originals, 27 replacements and 20 additions yield 619 files. The public copy requires a locally configured camera identity and normalizes whitespace in three sources. The extra live-frame check after a direct Home lock is a [public candidate with offline tests only](../../docs/VALIDATION.md#panel-1229). The original restore utility alone restores November.

The target layout uses `/home/nvidia` with the workstation checkout at `/home/nvidia/charging_navigation`. Keep its root compatibility modules and `src/` together. The tool expects the matching Nova2 workspace, ROS 2 Humble, a local terminal in the same desktop session and the [documented dependencies](../../robot_originals/ENVIRONMENT.md). The arm runs locally in ROS domain 67. Set `CHARGING_DOCKING_COMMAND` to the reviewed script or provide the `~/bin/charge_robot` link. The assembly command never installs, builds or starts anything.

Set `CHARGING_CAMERA_SERIAL` locally to the identity of the camera paired with the hand-eye calibration. The scan rejects missing or mismatched identities. Check the optics, template, home pose, tool geometry and calibration separately.

With the base connected, initial approval covers at most one observation move, camera alignment and connector prepositioning. A stable estimate at Home skips the move. Otherwise, the system selects and rechecks a single route. Depth and feedback checks continue during motion. Once stationary, the linked test allows up to 20 seconds for seven consistent measurements, then checks fresh data before planning. The 75 mm insertion requires separate approval.

Standalone test without the base retains staged terminal prompts and does not approach automatically. Scan-only mode requires separate movement confirmation, observes for up to 10 seconds at rest and ends without alignment or insertion. Home and base return are independent actions. [Measurement and approval criteria](../../docs/ARCHITECTURE.en.md#vision)

The camera has a blind spot below the lens. Joint arrival does not establish contact force, latching or electrical engagement. The base stop button controls the base only.
