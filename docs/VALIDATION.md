# 验证记录 / Validation evidence

<a name="panel-1229"></a>
## 2026-12-29 · 工作台与联动对接 / Workstation and linked docking

**公开版无设备测试**　[工作台回归](../tests/run_local.sh)通过 184 项，[原件与机械臂检查](../tests/run_arm.sh)通过 41 项，[增量和合成测试](../tests/run_jetson.sh)通过 140 项。后者在开发机执行，无需 Jetson 设备。[运行条件](TESTING.md)

**公开候选与现场版差异**　原位直接锁定时，公开候选在读取机械臂位姿后再次核对同一相机和停点的新测量。新增[四项模拟](../tests/test_home_refresh.py)覆盖快速回复、延迟期间有一致新测量、目标偏移 6 mm 和画面过期。此项没有部署到设备。

下表另列部署时的专项检查。各组覆盖范围有重叠。现场回放资料和安装记录保留在本地。

| 证据 | 能确认的结果 |
| --- | --- |
| 本机离线 | 新界面通过 69 项回归。切换地图后会清掉上一张图的起点残影。联动流程另有 5 组模拟，覆盖原位丢锁、单段观察、停稳重采与超时退出等分支。 |
| Jetson 离屏检查 | 69 项界面回归通过。1850 × 1016、1380 × 880、1280 × 800、1100 × 760 各检查 6 个视图，24 个场景的默认操作区都无需滚动，未发现裁切。展开工具和其他缩放设置另计。 |
| 隔离测试 | 本机和 Jetson 各通过 127 项联动功能检查和 17 项安装与回退模拟。两地运行的是同一批测试。 |
| 历史记录回放 | 三段停稳记录分别在 4.64、6.03、8.20 秒凑齐七帧。模拟 3 种规划延迟、机械臂即时回报时，9 组中 8 组完成交接，1 组超出记录。将回报延迟设为 250 ms 后，有 5 组在记录内完成交接。 |
| 现场安装 | 已在 Jetson 安装本轮联动改动和六个界面文件，核对版本并保留备份。安装检查期间没有发运动指令。 |

**仍待验证**　回放使用实测位姿和时间，模拟相机配对、停车与查询时序。它无法证明实际停距、机械臂定位精度或插接成功率。新版工作台仍需现场验证完整去程、对接、退枪回位和返程。电气充电未验收。

The public checkout passed 184 workstation checks, 41 archive and arm checks, and 140 overlay and synthetic checks on the development host. See [the test guide](TESTING.en.md).

The public candidate alone rechecks the live camera feed across the arm pose query after a direct Home lock. [Four simulated cases](../tests/test_home_refresh.py) cover a fast reply, fresh consistent updates, a 6 mm target shift, and an expired frame. This change has not been deployed.

Separate deployment checks overlap with those suites. The local workstation and Jetson each passed 69 offscreen UI checks. Six views at each of four sizes showed no clipping or scrolling in the default controls. Both hosts passed the same 127 isolated workflow checks and 17 installation and rollback simulations. Five additional local simulations covered the linked sequence.

Replays used three recorded observation windows and simulated timing. Eight of nine handoffs completed with an immediate arm response. One fell outside the recording. At 250 ms of simulated response delay, five completed within the available data. The Jetson installation was verified without commanding motion. An end-to-end hardware run with the revised panel is still pending. Electrical charging has not been validated.

## 2026-12-20 · 面板和 Jetson 增量 / Panel and Jetson overlay

- **公开源码**　从 11 月基线核对了当日 Jetson 的工作台、机械臂、视觉和适配器源码。面板保留包结构和外部配置。[增量清单](../patches/jetson/manifest.json)记录 27 个替换、20 个新增。组装到空目录得到 619 个文件，11 月原件保持不变。
- **无设备验证**　工作台 176 项，原件归档 41 项，新增视觉、停车与打包 16 项。离线窗口用合成地图检查了切换相机页与正常关闭。首页截图来自这套界面，没有现场地图。
- **回放证据**　此前在 Jetson 对历史图像做过离线比较，三段中共有 46 帧适用新的初始角校正。一组斜视片段的角度极差从 6.71° 降到 2.57°，另一段的局部区间从 1.24° 增到 1.79°。极差描述重复性。没有独立真值来判定绝对精度。
- **仍需现场复核**　此前有一次枪头预备规划完成后、发动作前丢失停车凭证。现版记录失败分路，旧记录无法区分具体原因。发布过程中没有重新部署、运行实机 test、插入、导航、充电或 ROS 集成仿真。

The package was checked against the Jetson sources. The offline build combines 599 originals and 47 overlay entries into 619 files. Checks covered 176 workstation cases, 41 archive cases and 16 synthetic perception, parking and packaging cases. The preview screenshot uses a synthetic map. Earlier replay showed lower angular spread in some clips and a small increase in another. Ground-truth accuracy and electrical engagement remain unverified. A historical loss of parking feedback before gun motion remains unattributed. No hardware workflow, live deployment or ROS integration run took place for this publication.

## 2026-11-08 首页与文档整理：本轮离线验证

只修改公开副本的双语首页、原创 SVG、文档布局/说明、配置忽略例外和机械臂测试入口；运行代码、入口、公开配置值与来源哈希未改。未连接或启动现场 ROS、机械臂、底盘或相机，也未部署至设备。

This update changes public presentation, documentation layout, the configuration README ignore exception and an arm test runner. Runtime implementations, entry points, public configuration values and source hashes are unchanged. No field connection, ROS nodes, motion, camera or deployment was performed.

| 命令 / Check | 本轮结果 / Result | 范围 / Scope |
| --- | --- | --- |
| `bash tests/run_local.sh` | 176 passed / 22 suites | 兼容入口、导入/路径、Qt、返程/控制、公开配置、来源清单 |
| `bash tests/run_arm.sh` | 61 passed / 7 suites | 归档来源、合成视觉时序、有限重建、75 mm 几何、假的模型命令 |
| Python AST + `bash -n` | Passed | 全部公开 Python 与 shell 语法；不执行控制入口 |
| 本地 Markdown 链接与原图比较 / Links and diagram comparison | Passed | 文件链接存在；中英文 test/home Mermaid 与 `1f118a1` 一致 |
| 中英文 SVG / SVG assets | Passed | XML/Qt SVG 渲染并人工查看，原创矢量图，无第三方图片 |
| 当前发布文件扫描 / Publication scan | No matches | 未见私钥/令牌、现场私网地址、个人账号路径或设备数据扩展名；扫描不是权属或安全保证 |

未重跑 ROS 隔离集成、原生看门狗或完整仿真，相关代码未变。软件通过不证明实体位移、插接、锁止、电气连接或实际充电。Native watchdog, isolated ROS integration and full simulation were not rerun; these results do not establish hardware acceptance.

许可复核未引入第三方材料；原创 SVG 沿用自有文档的 MIT。PyQt 官方仍声明 GPL v3/商业双许可，见 [Riverbank](https://www.riverbankcomputing.com/software/pyqt/intro)；DOBOT 固定上游及其他历史依赖缺项见 [第三方说明](../THIRD_PARTY_NOTICES.md)、[依赖记录](DEPENDENCIES.md)与 [DOBOT 核对](../arm_stack/DOBOT_DEPENDENCY.md)。没有补发或假定未知厂家授权。

No third-party assets were introduced. Dependency licensing remains separate; unresolved vendor permissions and historical noncommercial metadata remain recorded rather than assumed resolved.

## 历史现场证据 / Historical field evidence

下表保留自 `1f118a1` 首页，未在本轮重新实测。Preserved from the published home page; not rerun in this update.

| 功能 | 已有证据 | 边界 |
| --- | --- | --- |
| 地图、键控、导航去程 | 历史现场使用记录 | 不承诺通用导航精度 |
| 单击原始里程返程 | 用户报告早期版本完整返程成功；本地回归 | 最新改动及目录整理未完成新一轮实车验收 |
| ICP 对齐、V3 枪头预备位 | 用户提供逐段执行成功日志 | 后续插入曾超时，完整电气充电未验证 |
| 停止、失联、任务取消 | 合成数据、假发布器和离线 Qt 回归 | 不替代真实设备验收 |
| 物理急停与下位机断连停车 | 用户报告验证 | 不表述为本仓库自动测试结果 |

| Capability | Evidence | Remaining limits |
| --- | --- | --- |
| Mapping, manual control, outbound navigation | Historical field use | No general accuracy claim |
| Click-to-return | User reported complete return on earlier versions; offline regressions | Latest changes and source reorganization need new field acceptance |
| ICP alignment and V3 pre-insertion pose | User-provided successful stage logs | Later insertion timed out; full electrical charging is unverified |
| Stop, disconnect, cancellation | Synthetic input, fake publishers, offline Qt tests | Not hardware acceptance |
| Hardware emergency stop and controller disconnect stop | User confirmation | Not an automated test result |

## 既有发布阶段记录 / Earlier publication records

以下为此前核查与测试记录，其中“本轮”仅指对应的历史阶段，不代表本次连接过现场。The following notes describe prior stages, not field work during this documentation update.

## 2026-11-08 公开目录整理 / Public source reorganization

本轮将实现迁至 src/charging_robot，保留根启动入口。原有 172 项本地回归通过；另加 4 项入口、路径及清单兼容测试。未启动现场服务、未部署、未进行实车验收。历史证据如下，不能视为本轮重新执行。

## 历史公开副本验证

本轮只读核对现场源码，包含重启后的 arm_process_guard 哈希；整理公开副本，没有向设备发送运动或启停命令。本轮记录与测试输出保留在本地审查目录，不提交真实日志、轨迹、地图、身份或授权。最新修改的现场运动验收不由这些离线测试代替。

### 当前本地验证

共172项通过，等价于 tests/run_local.sh 当前列出的21个测试模块。先运行原有测试入口的16个更新后模块，再分别运行5个新增模块；不把重复执行计入总数。

| 范围 | 数量 |
| --- | --- |
| 基础状态机/仲裁、原始来源闭环、速度和反馈边界、既有策略、驱动契约、单击、故障确认、时钟、Qt、launch/公开配置/隔离检查 | 112 |
| 按轮策略与独立工具/RViz目标选择 | 18 |
| 后台控制存活、普通停止不锁定、最新快照录制 | 42 |
| 合计 | 172 |

测试使用合成轨迹、临时目录、假发布器/假进程表和offscreen Qt。没有创建ROS节点、打开相机/串口、发真实信号给设备进程或调用机械臂test/home。配置保持disabled、commissioned=false，现场声明均false。模型资格测试已按新行为替换，未把旧的模型拒绝或GUI失焦停车预期算作仍然有效。

本次同时检查所有Python语法、shell语法、源码去敏、变更清单与哈希。新增公开适配仅包括外部命令路径、RViz配置路径和一处过时工具提示，现场安装文件不因公开适配被替换。

### 历史测试与限制

旧版 d8b9bd1 曾记录41项ROS沙箱集成和C++看门狗CTest 1/1（内部59断言）通过。这是历史结果，本轮未重新运行，不能当作当前全部修改的集成验收。tests/run_isolated.sh 及其ROS用例保留供后续在真正隔离的网络/PID/设备环境中复核；不能直接在实车ROS域运行。

当前GUI卡住但后台健康时自主运动可继续，GUI按钮可能暂不可用。现场需独立急停；记录无法检测新障碍，无后向自动避障。原始里程是速度积分，不能证明真实地面位移、识别所有轮滑或验证停距。整机/驱动崩溃时的MCU独立停车能力不由本轮假反馈测试证明。

发布默认不会启用实车；维护者设备上的既有成功不能直接移植为其他硬件、无人运行、机械臂插接或电气充电验收。
