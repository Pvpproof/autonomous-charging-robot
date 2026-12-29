# Autonomous Charging Robot for GB/T Electric Vehicles

[中文](README.md) · [System architecture](docs/ARCHITECTURE.en.md) · [How to use](docs/HOW_TO_USE.en.md) · [Validation](docs/VALIDATION.md) · [Development](docs/DEVELOPMENT.md)

A mobile base carries the connector to a vehicle. A Nova2 arm then uses a wrist camera to find the inlet, align the connector and insert it. A PyQt5 panel on Jetson brings together mapping, navigation, vision and arm controls on ROS 2 Humble.

**Why locate the inlet again after arrival?** A map tells the base where to park. Small changes in heading or inlet position still change what the arm sees. The arm registers a depth cloud first, then observes seven holes at close range to plan the connector trajectory from a fresh measurement.

> This is a supervised insertion research platform. The [public configuration](config/README.md) disables base motion. Joint arrival cannot establish contact force, latching or electrical engagement. Unattended charging acceptance and GB/T certification remain open.

## Operator panel

*Both screenshots show the offline panel with a synthetic map and a simulated camera frame.*

[![Map and station view in the charging robot workstation](images/panel-map-1229.png)](images/panel-map-1229.png)

Check lidar, odometry, localization and power across the top. Choose a station on the left, check the staging pose and heading on the map, then use the controls on the right to request navigation or an arm operation. **The red stop button controls only the base.**

[![Read-only camera view with the vision stage and pose overlay](images/panel-camera-1229.png)](images/panel-camera-1229.png)

Switch to **相机** to see the active vision process. ICP shows depth samples and V3 highlights the inlet features. Axes describe a single measurement. The panel reports a stable ICP lock and an arm stop latch separately. Opening this page never starts a second capture.

The December 29, 2026 workstation was installed on Jetson. The additional camera recheck after a direct Home lock in the public branch has only been tested offline. [Offscreen checks and replay results](docs/VALIDATION.md#panel-1229) cover the layout and handoffs. A complete run with the new panel and a moving robot is still pending.

### Preview without hardware

Use a graphical Linux session with PyQt5, NumPy, Pillow and PyYAML available to the system Python. Run the following from the repository root.

```bash
bash start.sh --offline
```

Open a map YAML file and edit station markers without connecting to ROS or devices. Site maps stay local. The [usage guide](docs/HOW_TO_USE.en.md) also covers model viewing and a planning-only demonstration.

## System architecture

[![The operator requests navigation, linked test or recorded return. One arbiter controls base velocity. Standstill feedback gates arm alignment.](docs/assets/system-architecture.en.svg)](docs/ARCHITECTURE.en.md)

Solid arrows carry requests and commands. Dashed arrows carry odometry and status. **After arrival the operator can choose return directly or try docking first.** Return requires an eligible trip, the same odometry session and available base control. It can proceed without a successful arm cycle.

| Stage | What the system does | Read the code |
| --- | --- | --- |
| Approach | Lidar helps check the initial pose. Nav2 drives to a staging pose, with speed limits near the station. The panel records driver odometry along the way. | [Localization and parking](src/charging_robot/navigation/) · [Arbitration](src/charging_robot/control/) |
| Find the inlet | A steady ICP lock at Home skips the move. Otherwise, the arm may change viewpoint once after checks. Once stationary, it allows up to 20 seconds for seven consistent measurements and finishes as soon as they agree. | [Vision](patches/jetson/charging_socket_vision/) · [Observation](patches/jetson/nova2_tools/view_trial.py) |
| Align and insert | After camera alignment, V3 estimates pose from seven holes. MoveIt plans the connector approach and axial insertion. Insertion requires separate confirmation. | [Workflow](patches/jetson/nova2_tools/charge_robot.sh) · [Execution checks](patches/jetson/nova2_tools/panel_steps.py) |
| Home and return | `Home` handles withdrawal and arm homing. Base return starts separately and tracks the recorded poses in reverse order. | [Arm homing](patches/jetson/nova2_tools/return_to_initial_pose.py) · [Route tracking](src/charging_robot/returning/raw_odom_mode.py) |

[Full-size diagram](docs/assets/system-architecture.en.svg) · **[Explore the architecture](docs/ARCHITECTURE.en.md)** · [Standstill and control ownership](docs/ARCHITECTURE.en.md#parking) · [ICP to V3 handoff](docs/ARCHITECTURE.en.md#vision) · [Why return uses raw odometry](docs/ARCHITECTURE.en.md#return)

## Source and deployment

| Goal | Start here |
| --- | --- |
| Trace startup to the panel and ROS | [start.sh](start.sh) → [Workstation](src/charging_robot/ui/app.py) → [ROS bridge](src/charging_robot/control/ros_bridge.py) |
| Inspect the December 2026 linked workflow | [Jetson overlay and offline assembly](patches/jetson/README.md#english) · [Environment requirements](robot_originals/ENVIRONMENT.md) |
| Find the November originals, template, calibration and DOBOT dependencies | [Field archive](robot_originals/README.md) · [Adapted reading copy](arm_stack/README.md) · [Same-robot restoration (Chinese)](docs/本车恢复说明.md) |
| Check the software or contribute | [Testing](docs/TESTING.en.md) · [Agent onboarding](AGENTS.md) · [Contributing](CONTRIBUTING.en.md) · [Changelog](CHANGELOG.md) |

**The linked version needs both the field originals and the overlay.** Restoring the November snapshot alone leaves the newer panel without its matching arm tools. Supply drivers, runtime dependencies, maps, navigation parameters and camera identity locally. Hand-eye calibration and connector compensation are specific to the original robot. [Deployment guide](docs/DEPLOYMENT.en.md)

## Evidence and licensing

[Validation notes](docs/VALIDATION.md) distinguish software checks, historical field records and operator reports. Wheel slip affects raw odometry. Return lacks automatic rear obstacle detection. Backend control may continue through a GUI stall, and the software base stop controls only the base. Hardware operation requires independent emergency stopping and on-site supervision.

Project-owned application code and documentation use [MIT](LICENSE). The project simulation retains Apache-2.0. DOBOT originals and other third-party material retain their respective terms. [Third-party notices](THIRD_PARTY_NOTICES.md) · [Dependency audit](docs/DEPENDENCIES.md) · [Documentation index](docs/README.md)
