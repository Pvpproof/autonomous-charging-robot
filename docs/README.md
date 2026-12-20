# 文档导航 / Documentation

[中文首页](../README.md) · [English home](../README.en.md)

| 阅读目标 / Purpose | 中文 | English |
| --- | --- | --- |
| 系统总图与一轮对接 / System and sequence | [系统架构](ARCHITECTURE.md) | [Architecture](ARCHITECTURE.en.md) |
| 定位、停车与返程 / Base control | [去程](ARCHITECTURE.md#outbound) · [停车凭证](ARCHITECTURE.md#parking) · [返程](ARCHITECTURE.md#return) | [Approach](ARCHITECTURE.en.md#outbound) · [Standstill](ARCHITECTURE.en.md#parking) · [Return](ARCHITECTURE.en.md#return) |
| 联动 test 与进程通信 / Linked workflow and IPC | [视觉到插入](ARCHITECTURE.md#vision) · [接口](ARCHITECTURE.md#interfaces) | [Vision and insertion](ARCHITECTURE.en.md#vision) · [Interfaces](ARCHITECTURE.en.md#interfaces) |
| 12 月增量 / Jetson overlay | [配套源码和离线组装](../patches/jetson/README.md) | [Assembly guide](../patches/jetson/README.md#english) |
| 开始使用 / Get started | [How to use](HOW_TO_USE.md) | [How to use](HOW_TO_USE.en.md) |
| Agent 与开发者接手 / Development handoff | [AGENTS.md](../AGENTS.md) · [开发指南](DEVELOPMENT.md) | [Agent onboarding](../AGENTS.md) · [Development](DEVELOPMENT.md) |
| 11 月原版 test/home / November originals | [机械臂流程](ARM_WORKFLOWS.md) | [Arm workflows](ARM_WORKFLOWS.en.md) |
| 离线预览、外部依赖与现场边界 / Preview and integration | [部署](DEPLOYMENT.md) | [Deployment](DEPLOYMENT.en.md) |
| 选择合适的无硬件测试 / Select hardware-free checks | [测试](TESTING.md) | [Testing](TESTING.en.md) |

- [验证记录 / Evidence](VALIDATION.md)：当前软件检查与历史现场证据分开记录。
- [返程实现 / Recorded-route return](RAW_ODOM_RETURN.md) · [早期候选说明 / Historical candidate](RETURN_CANDIDATE.md)。
- [机械臂源码阶段记录 / Arm inventory history](ARM_SOURCE_SCOPE.md)；当前版本关系见[源码目录](ARCHITECTURE.md#source)。
- [依赖核查 / Dependency audit](DEPENDENCIES.md) · [第三方许可 / Notices](../THIRD_PARTY_NOTICES.md) · [Git 使用](GIT_GUIDE.md)。
- [来源清单 / Provenance](source-manifest.json) · [迁移映射 / Source mapping](source-layout.json)。

## 架构图与历史记录 / Diagrams and history

- [中文总图](assets/system-architecture.svg) · [English overview](assets/system-architecture.en.svg) 以 [12 月 20 日源码](https://github.com/Pvpproof/autonomous-charging-robot/tree/d31534cb369704457d290f603c75d51a03cd3c2d)为依据。模块或控制关系变化时同步更新两版。 / Update both architecture diagrams when control paths change.
- [历史模块图](assets/robot-overview.svg) · [Historical overview](assets/robot-overview.en.svg) 保留当时的验证范围。图例见[验证记录](VALIDATION.md)。 / These earlier diagrams describe historical evidence. None of the diagrams report live device state.
