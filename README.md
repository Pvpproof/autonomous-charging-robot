# 国标电车自动充电机器人

[English](README.en.md) · [系统架构](docs/ARCHITECTURE.md) · [使用指南](docs/HOW_TO_USE.md) · [验证记录](docs/VALIDATION.md) · [开发指南](docs/DEVELOPMENT.md)

移动底盘把充电枪送到车旁，Nova2 机械臂用末端相机找到充电口，再对准和插接。项目在 Jetson 上用 ROS 2 Humble 和 PyQt5 把建图、导航、视觉和机械臂操作放在同一个面板里。

**为什么到站后还要找一次充电口？** 地图给出的是小车该停在哪里。即使停在同一个点，车身朝向和充电口位置也可能有偏差。机械臂先用深度点云找口，再从近处看清七个孔，按当次测量规划枪头轨迹。

> 本项目用于有人监护的插接研究。[公开配置](config/README.md)默认禁用底盘运动。关节到位无法证明枪头锁止、接触力合适或已经通电。项目尚未完成无人值守充电验收或国标认证。

## 充电机器人工作台

*两张截图均来自离线工作台，使用合成地图和模拟相机画面。*

[![工作台的地图与充电点页面](images/panel-map-1229.png)](images/panel-map-1229.png)

顶部查看雷达、里程计、定位和供电。左侧选择充电点，在中间地图核对预停靠位置和车头朝向，再从右侧发起导航或机械臂操作。**右上角的红色按钮只停止底盘。**

[![相机页显示当前视觉阶段和位姿叠加](images/panel-camera-1229.png)](images/panel-camera-1229.png)

切到**相机**页，ICP 阶段看点云采样，V3 阶段看充电口特征点。坐标轴表示这一帧测到的位姿。是否已稳定锁定、机械臂是否因保护停止，分别看下方的两项状态。预览复用识别画面，打开页面不会另启相机。

2026 年 12 月 29 日的工作台已安装到 Jetson。公开版另外补充了 Home 原位锁定后的视觉复核，这一项仅经离线验证。[离屏测试与回放记录](docs/VALIDATION.md#panel-1229)覆盖界面布局和阶段交接。新版工作台仍需在实机上完整跑一轮。

### 无设备预览

在有图形桌面的 Linux 上，给系统 Python 安装 PyQt5、NumPy、Pillow 和 PyYAML。在仓库根目录运行以下命令。

```bash
bash start.sh --offline
```

可以打开自己的地图 YAML、查看界面和编辑点位。离线模式不连接 ROS 或设备，仓库不带真实场地地图。要看机械臂模型和纯规划演示，请读[使用指南](docs/HOW_TO_USE.md)。

## 系统架构

[![面板分别发起导航、联动 test 和轨迹返程。去程与返程共用底盘速度仲裁，停车反馈约束机械臂对接。](docs/assets/system-architecture.svg)](docs/ARCHITECTURE.md)

实线表示操作请求和控制指令，虚线表示里程与状态反馈。**到站后可以直接选返程，也可以先对接。** 返程要有本轮有效记录、同一里程会话和空闲的底盘控制权，插接成功并非前提。

| 环节 | 系统怎样做 | 从哪里读代码 |
| --- | --- | --- |
| 去充电点 | 激光雷达辅助核对初始位置，Nav2 导航到预停靠位。接近目标时限速，沿途记录驱动里程。 | [定位和停车](src/charging_robot/navigation/) · [速度仲裁](src/charging_robot/control/) |
| 找充电口 | 原位 ICP 锁稳就跳过靠近。未锁稳时，经检查最多换一次视角。停稳后最多观察 20 秒，七帧实测一致就提前结束等待。 | [视觉算法](patches/jetson/charging_socket_vision/) · [观察流程](patches/jetson/nova2_tools/view_trial.py) |
| 对准和插入 | 相机预对准后，V3 用七孔图像求姿态，MoveIt 规划枪头预备位和轴向插入。插入需要单独确认。 | [联动流程](patches/jetson/nova2_tools/charge_robot.sh) · [执行复核](patches/jetson/nova2_tools/panel_steps.py) |
| 回位与返程 | `Home` 处理退枪和机械臂回位。底盘返程单独发起，按本轮实际走过的位姿倒序跟踪。 | [回位](patches/jetson/nova2_tools/return_to_initial_pose.py) · [轨迹返程](src/charging_robot/returning/raw_odom_mode.py) |

[放大总图](docs/assets/system-architecture.svg) · **[深入了解系统架构](docs/ARCHITECTURE.md)** · [停车反馈与控制权](docs/ARCHITECTURE.md#parking) · [ICP 与 V3 怎样交接](docs/ARCHITECTURE.md#vision) · [为什么返程要用原始里程](docs/ARCHITECTURE.md#return)

## 源码与部署

| 阅读目标 | 入口 |
| --- | --- |
| 从启动脚本跟到界面和 ROS | [start.sh](start.sh) → [工作台](src/charging_robot/ui/app.py) → [ROS 桥接](src/charging_robot/control/ros_bridge.py) |
| 查看 2026 年 12 月的联动版本 | [Jetson 增量与离线组装](patches/jetson/README.md) · [现场环境要求](robot_originals/ENVIRONMENT.md) |
| 核对 11 月原件、模板、本车标定和 DOBOT 依赖 | [原件归档](robot_originals/README.md) · [源码阅读版](arm_stack/README.md) · [原车恢复说明](docs/本车恢复说明.md) |
| 运行软件检查或参与开发 | [测试指南](docs/TESTING.md) · [Agent 接手](AGENTS.md) · [贡献指南](CONTRIBUTING.md) · [更新日志](CHANGELOG.md) |

**还原联动版本需要原件和增量。** 仅恢复 11 月原件不会得到新版面板配套的机械臂程序。驱动、运行环境、地图、导航参数和相机身份需按设备准备。本车的手眼标定和枪头补偿不能直接套用到另一台机器人。[部署指南](docs/DEPLOYMENT.md)

## 验证范围与许可

[验证记录](docs/VALIDATION.md)区分了软件测试、历史现场记录和使用者反馈。原始里程会受轮滑影响，返程没有后向自动避障。界面卡顿时后台控制可能继续运行，底盘的软件停止也不控制机械臂。实机需要独立急停和现场监护。

自有应用和文档采用 [MIT](LICENSE)，自有仿真包保留 Apache-2.0，DOBOT 原件和其他第三方内容保留各自许可。[第三方声明](THIRD_PARTY_NOTICES.md) · [依赖核查](docs/DEPENDENCIES.md) · [全部文档](docs/README.md)
