# How to use

**December 29 panel** — Use the [December Jetson workflow](../patches/jetson/README.md#english) with the matching tools. The original recovery utility alone restores November and cannot provide the linked panel workflow.

[中文](HOW_TO_USE.md) · [Home](../README.en.md) · [Agent entry](../AGENTS.md) · [Development](DEVELOPMENT.md)

## 1. Get the repository

Extract the repository ZIP and open the directory containing `start.sh`, `README.md` and `robot_originals/`, or clone it:

```bash
git clone https://github.com/Pvpproof/autonomous-charging-robot.git
cd autonomous-charging-robot
```

| Goal | Entry |
| --- | --- |
| Inspect the UI and edit existing maps/targets | `bash start.sh --offline` |
| Develop the panel, navigation or return | `src/charging_robot/`; see [development guide](DEVELOPMENT.md) |
| Restore original arm/vision/template/calibration files on the same robot | `robot_originals/`; see [recovery guide](本车恢复说明.md) |
| Operate the separately deployed arm tools | `charge_robot test` / `charge_robot home` |
| Check sources without hardware or inspect planning demos | Sections 6 and 7 below |

This is a complete repository source bundle. ROS, Python environments, camera/base drivers and actual navigation maps remain deployment dependencies. `arm_stack/` is a path-adapted reading view; `robot_originals/` is the source for same-robot restoration.

## 2. Preview the panel offline

Install system Python with PyQt5, NumPy, Pillow and PyYAML. From a desktop terminal at the repository root:

```bash
bash start.sh --offline
```

Offline mode opens the panel without connecting to ROS or devices. Load a map YAML, edit a charging point and save it. Pan with the middle button, zoom with the wheel and cancel a drawing operation with the right button.

| Panel area | What to check |
| --- | --- |
| Header | Lidar, odometry, localization and two voltage readings. The 48 V input is marked unverified. The red button stops only the base. |
| Left | Base and lidar connection, maps, stations and keyboard controls. Expand the editor for coordinates and heading. |
| Center | Switch between saved map, live mapping and camera. A blank camera page is expected without an active vision process. |
| Right | Localization, outbound and return controls, arm connection, test and Home. A restored start marker still needs to be applied before it affects localization. |

## 3. Prepare the original robot environment

The originals preserve the `/home/nvidia` layout, ROS 2 Humble, the Nova2 workspace, RealSense SDK/Python bindings and `charging_robot_env`. See [environment requirements](../robot_originals/ENVIRONMENT.md) for observed versions and unverified installation steps. Calibration, home joints and compensation are specific to this robot.

For a requested same-robot restore, keep devices stationary and related services stopped, then preview:

```bash
/usr/bin/python3 robot_originals/deploy_originals.py
```

Only `--apply` copies files and backs up replaced files. Follow the [recovery guide](本车恢复说明.md) for restoration and `colcon` build steps. Copying sources does not install dependencies or start devices.

## 4. Use the mobile-base panel

### Configure hardware mode

Hardware use also requires base/lidar drivers, an integrated gated driver, the raw-odometry relay, valid Nav2 parameters and a map. Replace the example paths below with your actual installation:

```bash
export CHARGING_ROBOT_SETUP=/absolute/path/to/robot_ws/install/setup.bash
export CHARGING_GATED_DRIVER_PREFIX=/absolute/path/to/gated_driver/install
export CHARGING_NAV2_PARAMS=/absolute/path/to/nav2.yaml
export CHARGING_DOCKING_COMMAND=/home/nvidia/nova2_tools/charge_robot.sh
bash start.sh
```

See [raw odometry and driver integration](RAW_ODOM_RETURN.md) for relay build instructions and the base interface. Public configuration is `disabled` and `commissioned=false`; use a configured, accepted runtime installation for motion. A boolean change does not supply missing drivers or parameters.

For the linked workflow, set `CHARGING_CAMERA_SERIAL` in the launching environment to the identity of the calibrated camera. See [Nav2 and local configuration](DEPLOYMENT.en.md).

### Map and outbound

1. Load or import a map. Choose a station or click **地图点选新增**, drag out the stopping pose and heading, then select **保存点位**.
2. With the base and lidar connected and localization running, use **雷达辅助定位** to mark an approximate pose. Check scan alignment before applying it. Manual pose entry is also available.
3. Choose **去程：充电点** or set a map goal and choose **去程：地图目标**. Recording starts automatically. Wait for standstill and a completed route. **停止去程** cancels the trip without creating a complete return route.

### Optional arm workflow

- **联动 TEST** appears with a connected base. Initial approval covers at most one observation move, camera alignment and connector prepositioning. A stable lock at Home skips the observation move. If a move is needed, the arm checks a single route and resumes ICP at rest for up to 20 seconds. Failure to lock ends the attempt.
- Use **相机** to follow ICP and V3. The axes show the current frame. Check the separate indicators for stable ICP lock and the arm stop latch. Insertion requires its own decision. The dialog defaults to cancel.
- **独立 TEST** runs without a base connection and retains staged terminal prompts. It does not automatically move to get a better view.
- **退枪 / 回位 HOME** is a separate action and may withdraw the connector first. Verify that the arm is stowed before selecting **已收拢，释放底盘**. A closed terminal does not establish standstill.

### Return and manual control

A completed outbound route can be used without an arm test. Remain at the recorded endpoint in the same raw odometry session. Select **开始返程** once and confirm. **停止返程** or **停止底盘** cancels the base task. Re-record after an odometry restart or reset.

Select **键盘控制** for manual operation. Use W/S for forward and reverse and A/D to steer. Release the keys to stop, then choose **停车并退出**. Recorded routes cannot detect new obstacles. Hardware use requires on-site supervision and an independent emergency stop.

## 5. November originals · Run arm test / home independently

On the original robot with the originals deployed and its environment configured, invoke the commands separately:

```bash
charge_robot test
```

`test` sequences **ICP → camera alignment → V3 → 50 mm gun prepose → 75 mm linear insertion**. Each physical motion still requires terminal confirmation. Arm RViz displays the model, cloud and poses. Diagnose a readiness/planning failure before confirming further stages.

```bash
charge_robot home
```

`home` returns the arm to its saved joint pose, handling withdrawal first when the current cycle was inserted and unretracted. It does not return the base, and `test` does not invoke it automatically. See [arm workflows](ARM_WORKFLOWS.en.md) for state branches and architecture.

The original command link points to `/home/nvidia/nova2_tools/charge_robot.sh`. Without the link, use `bash /home/nvidia/nova2_tools/charge_robot.sh test` or `home`. These are hardware-facing operations, not installation checks to run in a source checkout.

## 6. Check sources without devices

From the repository root:

```bash
bash tests/run_arm.sh
```

This runs four existing suites covering source/original hashes, syntax, feedback readiness and synthetic V3 timing. It needs system Python and NumPy, and starts no camera or ROS control nodes. The full workstation regression entry is `bash tests/run_local.sh`, requiring ROS 2 Humble and Qt. Prefer tests relevant to your changes; see [development](DEVELOPMENT.md).

## 7. MoveIt / RViz planning demonstration

The repository includes `nova2_moveit` and project `charging_dock_sim`, not a full Gazebo physics setup. Install ROS/MoveIt and build both packages in a separate development environment with no real driver connected. Load that workspace:

```bash
source /opt/ros/humble/setup.bash
source /absolute/path/to/simulation_ws/install/setup.bash
ros2 launch charging_dock_sim charging_dock_demo.launch.py
```

The launch includes the Nova2 MoveIt demo and socket scene. The included demo control configuration uses `mock_components/GenericSystem`. From another terminal in the same simulation environment, request planning only:

```bash
ros2 run charging_dock_sim plan_docking --ros-args --params-file "$(ros2 pkg prefix charging_dock_sim)/share/charging_dock_sim/config/docking_params.yaml"
```

`plan_docking` uses plan-only requests and does not submit trajectory execution. The simulation YAML uses 35 mm insertion, distinct from real `test` at 75 mm. Building a fresh environment and running the full demo were not validated during this publication. The original package's `moveit_commander` dependency declaration needs checking; see [environment notes](../robot_originals/ENVIRONMENT.md).
