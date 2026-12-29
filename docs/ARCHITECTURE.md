# 系统架构 · 从地图到充电口

[首页](../README.md) · [English](ARCHITECTURE.en.md) · [使用指南](HOW_TO_USE.md) · [验证记录](VALIDATION.md)

小车停在哪里、充电口相对枪头在哪里、回去时应该沿哪条路走，分别由**地图定位、末端视觉和原始里程**回答。三者的误差来源不同。比如小车每次都停在同一个地图坐标，墙上的充电口挪了几厘米，机械臂仍要重新测量。

本文对应 2026 年 12 月 29 日的[面板源码](../src/charging_robot/)和 [Jetson 增量](../patches/jetson/README.md)。图中是启用并完成现场配置后的调用关系。[公开配置](../config/return_commissioning.json)保持 `disabled` 和 `commissioned=false`。

![一块操作面板连接 Nav2、原始里程返程和机械臂工具。速度仲裁控制底盘，停车复核约束联动 test。](assets/system-architecture.svg)

[放大查看总图](assets/system-architecture.svg) · 实线表示操作请求和指令，虚线表示反馈。上半部读底盘控制，下半部读机械臂对接。两部分交接时，面板仍要持续核对停车反馈。

[去程](#outbound) · [停车复核](#parking) · [视觉与插接](#vision) · [返程](#return) · [接口](#interfaces) · [源码版本](#source)

## 一轮操作怎样串起来

下图以连接了底盘的面板 `test` 为例。各段都要通过本轮复核。只测底盘时，可以跳过整个机械臂分支。

```mermaid
sequenceDiagram
    actor O as 操作员
    participant P as 面板与 ROS 桥
    participant B as 底盘与导航
    participant A as 视觉与机械臂
    O->>P: 选择充电点，发起去程
    P->>B: 提交地图目标，开始记录
    B-->>P: 持续回传里程和导航结果
    P->>P: 停稳后评估返程资格
    opt 操作员选择联动对接
        O->>P: 确认本轮 test
        P->>A: 占用底盘，提供本轮停车凭证
        A->>A: ICP，最多换位一次
        A->>A: 对准后用 V3 定位
        A-->>P: 到预备位，申请插入
        alt 单独确认且复核通过
            O->>P: 确认插入
            P->>A: 允许执行该计划
            A-->>P: 报告执行结果和关节到位情况
        else 取消、超时或复核失败
            P-->>O: 不执行插入
        end
        O->>P: 单独选择 Home
        P->>A: 核实插入状态，必要时先退枪再回位
    end
    opt 记录有效且底盘可用
        O->>P: 另外发起返程
        P->>B: 按倒序位姿闭环跟踪
        B-->>P: 回传里程和停稳状态
    end
```

图中省略了建图、设备连接和异常后的人工处置。到站不会触发 `test`，工具退出不会触发 `Home`，回位也不会触发返程。任何一步失败都不能把后续步骤当成已经完成。

<a name="outbound"></a>
## 1. 去程用地图，沿途另存一条轨迹

1. **定位。** 操作员加载地图，选择预停靠点。可选的[辅助定位](../src/charging_robot/navigation/localization_assist.py)在停稳时从最近五帧雷达中抽取三帧，结合地图核对候选位姿。结果先在[面板预览](../src/charging_robot/ui/assist_ui.py)，由操作员决定是否采用。
2. **导航。** [面板](../src/charging_robot/ui/app.py)创建本轮记录会话。[ROS 桥](../src/charging_robot/control/ros_bridge.py)向 Nav2 发送 `map` 坐标系的 `NavigateToPose` 目标。普通点走[地图目标行为树](../config/navigate_map.xml)，充电点走[专用行为树](../config/navigate_charge.xml)，调用 `ChargeApproach` 和 `charge_goal_checker`。
3. **靠站。** [充电点限速](../src/charging_robot/navigation/station_parking.py)按地图剩余距离收紧速度上限，从 85 cm 处的 0.25 m/s 降到 25 cm 处的 0.09 m/s。[仲裁器](../src/charging_robot/control/control_arbiter.py)在最终输出处拦截该模式的倒车请求。限速值只约束命令，实际车速要看反馈。
4. **收尾。** [记录会话](../src/charging_robot/returning/raw_odom_mode.py)区分导航报成功、实测停稳和返程资格。充电点停车报告按目标朝向分解前后、左右和角度偏差。10 cm、6° 是地图估计的报告参考值，无法量出枪头与插口的真实间隙。

现场若配置了[短墙禁行带](../src/charging_robot/navigation/wall_band.py)，它按地图指纹参与导航约束。原地图、AMCL 和雷达辅助定位仍使用真实可观测的墙面。公开仓库不含现场禁行区坐标和配套的代价地图插件。

<a name="parking"></a>
## 2. 车停了，为什么还要停车凭证

**到站是一条结果，停稳是需要持续验证的状态。** [机械臂入口](../src/charging_robot/ui/arm_tools_ui.py)在去程和到站核验期间等待记录收尾。选择联动 `test` 后，面板占用底盘，限制导航、键盘和返程接管，再通过[独立终端](../src/charging_robot/arm/arm_tool_terminal.py)启动工具。

[停车复核](../src/charging_robot/arm/view_base.py)把本轮调用身份、仲裁状态、普通里程与原始里程关联起来。启动前要求连续停稳至少 2 秒。运行时看的是**反馈本身的年龄加上快照在面板里停留的时间**。

例如，采样时里程已有 186.4 ms，过了 65.4 ms 才复核，合计 251.8 ms。超过 250 ms 的旧数据不能批准动作。仅凭这条记录也无法断定车动了。

联动测试在观察移动、相机预对准或枪头预备**尚未下发时**，可以原地等一份新快照。期限从最旧反馈算起，通常为 500 ms。若[仲裁器](../src/charging_robot/control/control_arbiter.py)独立记录到原始里程、普通里程和控制输出三路连续停稳，期限最多为 1 秒。面板重新核对位置、来源、控制权和本轮待执行步骤，只有新反馈满足 250 ms 时限才继续。位置或控制权变化、停车记录中断都会阻止继续。运动中和插入阶段不适用这段等待。

| 面板提示 | 能说明什么 | 先看哪里 |
| --- | --- | --- |
| ICP 已锁定 | 相机得到了通过视觉检查的候选位姿 | [锁定与复测](../patches/jetson/nova2_tools/view_trial.py) |
| 停车凭证已撤销 | 本轮停车条件或反馈时序未通过，不能继续依赖旧快照 | [反馈年龄与会话](../src/charging_robot/arm/view_base.py) |
| 轨迹目标被拒绝 | 规划后，执行适配器未接受这条目标 | [轨迹执行适配器](../robot_originals/nova2_ros2_ws/src/dobot_ros2_v4/dobot_moveit/dobot_moveit/action_move_server.py) |
| 工具已返回 | 终端里的程序已经结束，机械臂位置和底盘占用仍需核实 | [面板工具状态](../src/charging_robot/ui/arm_tools_ui.py) |

普通停止会取消当前底盘意图，恢复后不会自动续跑旧任务。仲裁故障、机械臂停止锁和视觉锁定各自独立。界面冻结时后台控制可能继续，底盘软件停止只管底盘。

<a name="vision"></a>
## 3. 同一台相机，先看轮廓，再看七个孔

### 在 Home 找到能拍清楚的位置

[ICP 程序](../patches/jetson/charging_socket_vision/test_vision_1217/socket_pose.py)用 D 形口沿和深度几何约束点云配准。原位锁稳就跳过观察移动。原位短暂锁定后反复丢锁，若尚未发动作、仍能确认是同一个充电口，可以重新判断是否靠近。单次漏帧不会触发移动。

1. **方向只选一次。** [选步程序](../patches/jetson/nova2_tools/view_scan.py)优先看口沿，轮廓不全时可用触点排列和局部深度辅助判断方向。黑色区域本身不能提供插入姿态。
2. **复核原路线。** 从左前、正前、右前选一条[路线](../patches/jetson/nova2_tools/view_path.py)，沿镜头前移 50～130 mm，横移最多 40 mm。规划后用新画面复核目标是否唯一、位置和深度是否一致、按原路线移动能否看全目标。反馈、路径和净空检查仍须通过。
3. **停稳再观察。** 移动中暂停 ICP，保留深度和反馈检查。联动测试停稳后最多等 20 秒，锁稳即结束等待。未锁定就结束本轮，不再换位或自动回位。若因深度覆盖不足中途停止，确认停稳后可能短时补采深度，仅供诊断，不会解锁或续跑。

### 从视觉测量到可执行轨迹

| 阶段 | 输入和输出 | 哪些条件阻止下一步 |
| --- | --- | --- |
| [ICP 预对准](../patches/jetson/nova2_tools/plan_camera_pre_align_nearest_ik.py) | 将相机坐标下的充电口位姿结合手眼标定与当前关节状态，规划相机观察位 | 取值不稳、没有合适轨迹或执行未验证 |
| [V3 精定位](../patches/jetson/charging_socket_vision/pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3/live_core.py) | ICP 释放相机后，用 RGB 图像的七孔几何与 PnP 求位姿。重新检测出的结果还要靠新帧确认 | 相机未交接、测量过期、几何或工作距离不合格 |
| [枪头预备](../patches/jetson/nova2_tools/plan_charging_gun_prepose.py) | 冻结本轮 V3 目标，结合枪头工具中心点与补偿，规划到口外名义 50 mm 处 | 计划不属于本轮、实际起点不符或终点复核失败 |
| [轴向插入](../patches/jetson/nova2_tools/plan_insertion_cartesian.py) | 从已验收的预备位另行规划 75 mm 笛卡尔直线，经[单独确认](../patches/jetson/nova2_tools/panel_steps.py)后才可提交 | 路径不完整、拒绝或确认超时、反馈不合格 |

[稳定取值](../patches/jetson/nova2_tools/stable_pose_selection.py)按时间戳去重。三个阶段的条件各不相同。

| 阶段 | 满足条件的测量 |
| --- | --- |
| Home 原位 ICP | 初始观察窗口最多 4 秒。至少 6 次不同测量，跨度至少 0.7 秒。 |
| 换位并停稳后的 ICP | 3 秒内取得 7 帧完整实测，两两位置差不超过 3 mm、方向差不超过 3°。相邻实测间隔最多 1 秒，已处理帧间隔最多 0.4 秒。口沿或深度短暂缺测时，满足一致性检查可跳过，缺测和待确认结果都不计数。 |
| V3 枪头预备 | 至少 15 次测量，跨度至少 1 秒。第一份新鲜、成对且有效的位姿确定本轮数据来源，随后更换来源会中止取值。 |

原位直接锁定时，公开候选在查询机械臂位姿后再核对同一轮相机数据，只从规划开始后采到的合格实测里选取目标。这项修订仅做过[离线验证](VALIDATION.md#panel-1229)。

换位后的七帧用于对照。规划程序用至少两次近期实测复核，从规划开始后取得的新测量中选择目标，查询机械臂位姿期间也要核对变化。历史锁定结果不能直接当作目标。以上阈值衡量测量的一致性，绝对对接精度仍需独立测量。

**谁可以发动作？** [联动入口](../patches/jetson/nova2_tools/charge_robot.sh)的首次授权覆盖最多一次观察、相机预对准和枪头预备。规划程序生成轨迹后，[执行程序](../patches/jetson/nova2_tools/execute_pending_trajectory.py)还要复核起点、机器人反馈和本轮授权，才会提交给 Nova2。插入确认绑定本轮计划。独立 `test` 保留分段终端提示。

**怎样回位？** 单独选择 `Home`。若本轮记录明确已插入且未撤回，先[沿插入轨迹退枪](../patches/jetson/nova2_tools/retract_inserted.py)，成功后再[回初始姿态](../patches/jetson/nova2_tools/return_to_initial_pose.py)。退枪失败会中止正常回位，插入状态不明时需现场处置。相机下方有盲区，关节到位无法验证接触力、锁止或通电。

<a name="return"></a>
## 4. 返程跟踪小车走过的路

Nav2 给出去程规划，实际车轮走过的路径可能有偏差。[原始里程转发器](../native/raw_odom_relay.cpp)从驱动的 `/odom` 取位姿和速度，保留来源与时间信息。去程完整到达、停稳、记录有效后，才可能形成返程候选。中途取消不能生成候选。

操作员可以跳过对接直接选择返程。若用过机械臂，仍需核实已收拢并释放底盘占用。[返程控制器](../src/charging_robot/returning/raw_odom_mode.py)把记录位姿倒序排列，持续用当前位置计算线速度和角速度。地面打滑会让驱动积分产生误差，按时间倒放原速度也无法修正这种偏差。

按轮模式将运行身份绑定到路线，目标速度 0.15 m/s 和反馈上限 0.4 m/s 含义不同。当前模式保留路线相关的时间、距离、偏离与无进展检查。里程会话变化后不能直接沿用旧记录。**返程没有后向自动避障**，沿途需要现场监护。[返程实现与限制](RAW_ODOM_RETURN.md)

<a name="interfaces"></a>
## 5. 进程之间传什么

| 接口 | 数据方向 | 用途 |
| --- | --- | --- |
| `/scan`、`/odom` | 雷达、驱动 → ROS 桥 | 雷达与里程反馈 |
| `/charging_control/raw_odometry` | 原始里程转发器 → 桥与仲裁器 | 检查来源、时序和会话，记录与跟踪位姿 |
| `/charging_control/navigation`、`/charging_control/authority` | Nav2、控制桥 → 仲裁器 | 分别传导航速度、控制模式与授权信息 |
| `/charging_control/chassis`、`/charging_control/status` | 仲裁器 → 底盘驱动、面板 | 分别传最终速度命令和仲裁状态。软件发出不等于车轮已执行 |
| 本机终端与本轮状态文件 | 面板 ↔ 机械臂工具 | 关联终端、周期、计划和确认。机械臂进程使用本机 ROS 域 67 |
| `/nova2_group_controller/follow_joint_trajectory` | 执行程序 → Nova2 轨迹适配器 | 提交关节轨迹，检查动作是否接收与完成 |
| Unix 数据报 | [预览发送端](../patches/jetson/charging_socket_vision/panel_camera_feed.py) → [面板相机页](../src/charging_robot/ui/camera_page.py) | 发送阶段画面和坐标轴。预览仅供显示，不参与控制，联动 test 无需机械臂 RViz |

底盘话题的重映射见[启动文件](../src/charging_robot/navigation/navigation_launch.py)，仲裁器的订阅和输出见[控制节点](../src/charging_robot/control/control_arbiter_node.py)。[后台租约](../src/charging_robot/control/run_lease.py)和[驱动看门狗](../native/driver-watchdog/README.md)在面板刷新之外工作。

<a name="source"></a>
## 6. 从哪个版本读代码

| 目录 | 对应内容 |
| --- | --- |
| [src/charging_robot](../src/charging_robot/) | 当前工作台的界面、导航、控制、返程、机械臂入口和共享模块 |
| [robot_originals](../robot_originals/README.md) | 2026 年 11 月 9 日的 599 个原文件，含模板、标定、DOBOT 依赖和仿真。另见[原版逐步流程](ARM_WORKFLOWS.md) |
| [patches/jetson](../patches/jetson/README.md) | 12 月版替换 27 个文件并新增 20 个，与原件合成 619 个文件。单独复制这个目录会缺依赖 |
| [arm_stack](../arm_stack/README.md) | 适配了路径的源码阅读版。原车恢复使用原件，复现联动功能再配合增量 |

根目录 `app.py`、`control_arbiter_node.py`、`arm_tool_terminal.py`、`docking_console.py` 和 `navigation.launch.py` 保留启动兼容性。实现位于包内，使用完整包名导入。[路径定义](../src/charging_robot/paths.py)以 `PROJECT_ROOT` 定位配置、地图、日志和原生工具。[文件映射](source-layout.json) · [来源清单](source-manifest.json) · [开发与测试](DEVELOPMENT.md)

模型与纯规划演示使用另一个场景。自有 `charging_dock_sim` 中的 35 mm 是仿真示例值，实机工具链规划 75 mm。独立的 `dobot_gazebo` 物理仿真包未收录。[模型来源](../arm_stack/DOBOT_DEPENDENCY.md) · [环境说明](../robot_originals/ENVIRONMENT.md)
