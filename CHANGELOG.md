# 更新日志 / Changelog

## 2026-12-29 · 工作台与联动测试 / Workstation and linked test

- 工作台并排显示机械臂保护锁与 ICP 状态，地图和相机共用中央视图。修复切图时旧起点残影。 / The panel separates the arm stop latch from ICP lock status, shares the center view between map and camera, and clears stale start markers on map changes.
- 联动测试只选择一条观察路线。靠近停稳后最多等 20 秒，七帧实测一致后再用新画面复核。 / Linked test rechecks a single observation route and allows up to 20 seconds at rest for seven consistent measurements. Fresh observations confirm the planning target.
- 动作下发前可在连续停稳证据有效时等新反馈。运动保护和插入确认保留。 / Before dispatch, the workflow can wait for fresh feedback while standstill remains verifiable. Motion checks and separate insertion approval remain in force.
- 公开候选额外复核 Home 直接锁定后查询机械臂位姿期间的画面，尚未装机。 / The public candidate rechecks the live camera feed across the arm pose query after a direct Home lock. This follow-up is offline only.
- [安装与验证范围 / Installation and validation](docs/VALIDATION.md#panel-1229)

## 2026-12-20 · 系统架构 / System architecture

- 中英文首页新增系统总图。[架构详解](docs/ARCHITECTURE.md)串起去程、停车复核、ICP 与 V3 交接、插入确认和独立返程。 / Both home pages now feature a system diagram. The [architecture guide](docs/ARCHITECTURE.en.md) traces one cycle and links its interfaces to source code.

## 2026-12-20 · Jetson

- 面板新增相机页、机械臂连接和使能管理、锁定状态与停车反馈诊断。 / The panel now shows camera overlays, arm connection and enable controls, lock state and parking diagnostics.
- 雷达辅助定位、充电点限速和到站偏差报告。 / Added lidar-assisted pose preview, station approach limits and stopping error reports.
- 联动 test 最多换一次观察位置，停稳后再运行 ICP。V3 可重新检测七孔。插入须独立确认。 / Linked test permits one observation move, resumes ICP at rest and can reacquire the seven V3 features. Insertion has its own confirmation.
- [47 个增量文件及离线组装 / 47-file overlay and offline assembly](patches/jetson/README.md) · [验证与限制 / Evidence](docs/VALIDATION.md)

## Unreleased — 2026-11-08

- 精简双语首页，增加原创机器人模块 SVG 与明确证据图例；保留 test/home 流程图到折叠区，逐步流程归入文档。 / Refresh bilingual home pages with original evidence-labeled SVGs and preserved collapsible test/home diagrams; move detailed steps to guides.
- 汇总文档导航，将依赖/Git 指南归入 docs，补配置与测试目录说明及无硬件机械臂测试入口。 / Consolidate documentation and add configuration/test guides plus a hardware-free arm test runner.

- 自有源码迁至 `src/charging_robot` 六个职责目录；保留原启动入口与配置位置。 / Organize owned sources into six packages; preserve launch entry points and configuration locations.
- 增加中英文项目说明、流程/架构图、部署、测试和贡献指南。 / Add bilingual project, architecture, deployment, testing and contribution documentation.
- Pvpproof 自有代码选用 MIT，明确第三方许可边界。 / Apply MIT to Pvpproof-owned code with explicit third-party exclusions.
- 本轮为公开副本整理，未部署至设备。 / Public-copy reorganization only; not deployed to hardware.

## 41eca1b — 已发布基线 / Published baseline

独立机械臂工具、按轮实际轨迹返程、移除未经标定曲率分类、普通停止取消任务、后台自主租约和里程新鲜度修复。历史现场报告与本地验证范围见来源清单和验证记录。

Independent arm tools, per-route return, removal of uncalibrated curvature classification, non-latching ordinary cancellation, backend leases and feedback freshness fixes. See provenance and validation records for evidence boundaries.
