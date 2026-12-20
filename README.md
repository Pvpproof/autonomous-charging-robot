# 国标电车自动充电机器人

[English](README.en.md) · [How to use](docs/HOW_TO_USE.md) · [Agent 接手](AGENTS.md) · [文档导航](docs/README.md) · [部署](docs/DEPLOYMENT.md) · [测试](docs/TESTING.md)

在一块 ROS 2 / PyQt5 面板上完成建图、定位、去程和轨迹返程，用 Nova2 机械臂、深度相机、ICP 与七孔 PnP 研究国标充电口的定位与插接。

**2026-12-20 更新** · [Jetson 源码与组装](patches/jetson/README.md) · [验证记录](docs/VALIDATION.md) · [更新日志](CHANGELOG.md)

- **底盘**可用雷达辅助核对初始位置。去充电点时接近目标逐步限速，停稳后显示位置和朝向偏差。
- **视觉**在面板同一视窗显示 ICP 点云、V3 特征点与坐标轴。原位未锁定时，满足条件才换一次观察位置，停稳后重测。
- **操作**把机械臂连接、使能、取消使能、断开和锁定状态集中到面板。对接、回位和底盘返程分别启动。

![新版面板离线预览，合成地图包含两个示例充电点](docs/assets/panel-offline.png)

*离线界面截图，使用合成地图。公开配置默认禁用底盘运动。此版本用于有人监护的研发，尚未完成无人值守充电验收或国标认证。*

<details>
<summary>查看系统模块与历史验证范围</summary>

![机器人模块与历史验证范围](docs/assets/robot-overview.svg)

颜色说明见[验证记录](docs/VALIDATION.md)。图中记录的是历史状态。

</details>

## 关键技术

| 模块 | 解决的问题 | 证据与当前边界 |
| --- | --- | --- |
| 底盘导航 | 用 Nav2 与统一地图面板把机器人送到充电点，并记录完整去程。 | 历史现场使用；驱动、地图与导航参数需另配。 |
| 视觉定位 | ICP 粗定位衔接 V3 RGB PnP 稳定测量，为相机对齐和枪头预备位提供目标。 | 有逐段成功日志；不等于插入成功。 |
| 机械臂插接 | 本轮视觉目标用于预对准、50 mm 枪头预备位和 75 mm 直线插入规划。 | 联动 test 单独确认最后插入，关节到位无法证明接触力、锁止或充电。 |
| 轨迹返程 | 在同一原始里程会话内倒序跟踪实际记录位姿，避免仅按时间重播速度。 | 早期完整返程有用户成功报告；最新版本待复核，无新增障碍检测。 |
| 控制与诊断 | 以单一速度仲裁、后台租约、反馈新鲜度和取消状态管理各控制源。 | 合成回归与离线 Qt 验证；不替代硬件急停。 |
| 模型与规划 | 用显式模型和禁止执行的 MoveIt 入口检查模型与规划链。 | 原版 Nova2 模型、MoveIt、执行适配器与自有仿真包已收录；本次未运行验收，独立 Gazebo 包未包含。 |

## 快速开始

安装好系统 Python、PyQt5、NumPy、Pillow 和 PyYAML 后，在仓库根目录运行：

```bash
bash start.sh --offline
```

离线预览不连接设备；仓库不附真实地图。机械臂归档的静态与合成测试使用 `bash tests/run_arm.sh`（系统 Python 与 NumPy），工作台回归使用 `bash tests/run_local.sh`（另需 ROS 2 Humble Python 包）。[完整测试说明](docs/TESTING.md)

真实集成前阅读[部署指南](docs/DEPLOYMENT.md)与[中文恢复说明](docs/本车恢复说明.md)：面板公开配置保持 `disabled`、`commissioned=false`。原版机械臂源码、DOBOT 依赖、模板和本车标定已收入 `robot_originals/`；ROS、相机驱动、Python 环境与底盘导航地图/参数仍按[环境说明](robot_originals/ENVIRONMENT.md)准备。

## How to use · 使用方法

1. **先看界面：** 下载并解压仓库，安装系统 Python、PyQt5、NumPy、Pillow、PyYAML，在根目录运行 `bash start.sh --offline`。
2. **准备实车：** 按[环境说明](robot_originals/ENVIRONMENT.md)配置 ROS 2 Humble、相机和驱动；同车机械臂原件、模板与标定按[恢复说明](docs/本车恢复说明.md)部署。公开配置默认禁用实车运动。
3. **使用面板**　选地图和点位，核对定位，发起去程。停稳并保存记录后，可单独返程或使用机械臂。联动 test 需要[配套增量](patches/jetson/README.md)和本机相机身份配置。
4. **机械臂与仿真：** 原车使用 `charge_robot test` / `charge_robot home`；无真机的 MoveIt/RViz 规划演示使用 `charging_dock_sim`，具体命令见[完整使用指南](docs/HOW_TO_USE.md)。

**让其他 Agent 接手开发：** 先读 [AGENTS.md](AGENTS.md)，再看[开发指南](docs/DEVELOPMENT.md)。其中列出源码职责、原件与派生副本关系、兼容入口、任务对应测试及当前验证边界，无需历史聊天。

## 演示视频

**演示视频待补充。**

## 模块详情与流程

<details>
<summary>底盘、返程与控制：操作选择和模块边界</summary>

## 操作流程

同一面板分为地图与点位、定位与去返程、机械臂工具三个区域。到点后由用户分别选择工具和返程，不要求机械臂成功才能返程。

```mermaid
flowchart LR
  A[建图与设置充电点] --> B[启动定位]
  B --> C[去充电点并自动记录]
  C --> D[完整到达并停稳]
  D --> E[用户选择]
  E --> F[面板 test]
  E --> G[home 独立回位]
  E --> H[单击轨迹返程]
  H --> I[返回记录起点]
```

中途取消的去程不形成可返程记录。返程按同一原始里程计会话中的倒序位姿闭环计算线速度、角速度，不按时间机械重播速度。普通停止取消当前任务；旧任务不会自动恢复。

## 功能架构

```mermaid
flowchart TB
  UI[PyQt5 三分区面板] --> BR[ROS Bridge 与后台状态]
  BR --> NAV[外部 Nav2 导航]
  BR --> REC[原始里程记录与返程跟踪]
  NAV --> ARB[单一速度仲裁]
  REC --> ARB
  ARB --> DRIVER[外部门禁驱动与看门狗]
  DRIVER --> BASE[移动底盘]
  BASE --> RELAY[原始里程 relay]
  RELAY --> REC
  UI --> TERM[独立 test / home 终端]
  TERM --> ARM[自有 charge_robot / ICP / V3 · 外部 MoveIt]
```

本仓库包含面板、桥接、记录/返程、仲裁及自有原生辅助组件；原版机械臂、视觉工具链与本车恢复资料见 `robot_originals/`。底盘硬件驱动和导航地图/参数按实际设备配置。

</details>
<details>
<summary>视觉与机械臂：源码范围、缺件与集成</summary>

原版源码和恢复配置见 [robot_originals](robot_originals/README.md)：599 个原文件覆盖 `charge_robot test/home`、ICP/V3、充电口点云模板、手眼标定、回位姿态、枪头补偿、自有仿真，以及现用 DOBOT 驱动/模型/MoveIt 依赖。原件逐文件核对哈希，不再使用早期重建工作流。[arm_stack](arm_stack/README.md) 保留路径适配后的源码阅读视图；同车恢复以 `robot_originals/` 为准。面板仍通过独立终端调用已部署的工具。[环境与待验证事项](robot_originals/ENVIRONMENT.md)

</details>
<details>
<summary>test：ICP → 相机对齐 → V3 → 预备位 → 插入</summary>

底盘已连接时，联动 test 的首次确认包含最多一次观察移动、相机预对准与枪头预备。任一必要检查失败即中止。独立 test 保留逐段确认。两种模式均不会自动启动 Home 或底盘返程。

```mermaid
flowchart TD
  A[面板确认本轮 test] --> B{Home 位 ICP 稳定锁定}
  B -->|是| C[预对准规划与执行]
  B -->|否| D{方向唯一且路径与净空复核通过}
  D -->|否| X[停止，现场核实]
  D -->|是| E[一次观察移动，停稳后再做 ICP]
  E -->|锁定| C
  E -->|仍未锁定| X
  C --> F[V3 七孔定位与稳定取值]
  F --> G[枪头预备位与终点验收]
  G --> H[规划 75 mm 插入]
  H --> I{面板确认插入}
  I -->|确认并复核通过| J[执行插入与关节验收]
  I -->|取消| X
```

[12 月联动流程](patches/jetson/README.md) · [11 月原件逐步说明](docs/ARM_WORKFLOWS.md)

</details>
<details>
<summary>home：撤回与机械臂回位</summary>

`home` 指机械臂初始姿态，不是底盘起点；撤回失败会中止正常回位。

```mermaid
flowchart TD
  H[charge_robot home] --> CONF[用户确认回位]
  CONF --> Q{插入状态}
  Q -->|成功插入且未撤回| RET[先撤回至插入前预备位]
  Q -->|未插入或已撤回| CLEAN[结束视觉与规划，读取目标和反馈]
  Q -->|插入未完成| MAN[先 insert-back，或人工确认已完全退出]
  MAN --> CLEAN
  RET -->|成功| CLEAN
  RET -->|失败| STOP[中止正常回位]
  CLEAN --> AT{已在初始姿态容差内？}
  AT -->|是| OK[确认回位完成]
  AT -->|否| CHECK[检查使能、报警与 MovJ 服务]
  CHECK --> MOVE[发送一次 MovJ，等待实际到位]
  MOVE --> OK
```

[逐步说明 / Step-by-step guide](docs/ARM_WORKFLOWS.md)

</details>
<details>
<summary>模型与规划：外部依赖及验证边界</summary>

## 仿真与规划

```mermaid
flowchart LR
  U[明确指定的本地 URDF] --> M[原版模型显示入口]
  J[已有真实或隔离测试关节反馈] --> M
  M --> V[RViz 模型与 TF]
  D[已收录 DOBOT Nova2 MoveIt 配置] --> P[纯规划入口：执行关闭]
  P --> R[规划结果供检查]
  G[自有 charging_dock_sim] --> S[ROS 2 规划演示与 RViz]
```

已收录原车模型启动脚本、Nova2 URDF/SRDF/网格、MoveIt 配置、执行适配器及自有 `charging_dock_sim`。本车手眼标定另存于 `robot_originals/`；自有仿真示例的插入距离为 35 mm，与实机工具链的 75 mm 目标分开。独立 `dobot_gazebo` 物理仿真包未包含，本次未构建或运行仿真。DOBOT 原件保留原许可；现场目录无 Git 元数据，不能宣称整套副本对应某个确定上游提交。见 [DOBOT 来源与许可](arm_stack/DOBOT_DEPENDENCY.md)与[环境说明](robot_originals/ENVIRONMENT.md)。

</details>

## 仓库导航

| 路径 | 内容 |
| --- | --- |
| `src/charging_robot/` | `ui`、`navigation`、`returning`、`arm`、`control`、`shared` 六个职责包 |
| [patches/jetson/](patches/jetson/README.md) | 12 月机械臂与视觉增量、清单和离线组装工具 |
| [robot_originals/](robot_originals/README.md) | 599 个原车文件、模板标定、DOBOT 依赖、哈希清单与恢复工具 |
| [arm_stack/](arm_stack/README.md) | 由原件整理的视觉/机械臂/仿真源码阅读视图及来源说明 |
| [native/](native/driver-watchdog/README.md) | 自有原始里程 relay、命令看门狗与 PTY 测试 |
| [docs/](docs/README.md) | 架构、操作流程、部署、测试、依赖与验证记录 |
| [config/](config/README.md) · [examples/](examples/nav2.placeholder.yaml) | 默认禁用的公开配置与不能用于导航的占位参数 |
| [tests/](tests/README.md) | 工作台回归、归档合成测试和另行隔离的 ROS 集成测试 |

保留根目录兼容入口。[源码位置映射](docs/source-layout.json)包含新增的预览、辅助定位和停车核对模块。

## 验证与许可

历史实测、用户报告与本轮离线验证分别记录在[验证说明](docs/VALIDATION.md)，不把源码收录或软件测试当作实车验收。原始里程不能消除轮滑；返程不能发现新增障碍。界面卡顿时健康后台控制可能继续，需独立硬件急停。

自有应用代码及本仓库原创 SVG 图采用 [MIT](LICENSE)，原自有仿真包保留 Apache-2.0。随附 DOBOT 原件保留 Dobot LICENSE 与各包原有声明；PyQt GPL/商业许可、历史建图包声明等依其原条款。本车标定与配置经作者授权公开；密码、密钥、无关运行日志及真实导航地图/轨迹未纳入。[第三方边界](THIRD_PARTY_NOTICES.md) · [依赖核查](docs/DEPENDENCIES.md)

[贡献指南](CONTRIBUTING.md) · [更新日志](CHANGELOG.md) · [源码来源](docs/source-manifest.json)

## 完整系统下载范围

本次交付覆盖整个仓库：底盘面板、地图与点位、导航和实际轨迹去返程、机械臂 test/home、ICP/V3 相机程序、充电口模板、本车标定、DOBOT 模型与 MoveIt、自有仿真及全部使用说明。完整系统源码包按原车恢复布局附带 robot_originals，不是仅机械臂包。软件环境仍按文档安装，独立 Gazebo 物理仿真包未包含。详见 [中文恢复说明](docs/本车恢复说明.md)。
