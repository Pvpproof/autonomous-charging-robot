# Autonomous Charging Robot for GB/T Electric Vehicles

[中文](README.md) · [How to use](docs/HOW_TO_USE.en.md) · [Agent entry](AGENTS.md) · [Documentation](docs/README.md) · [Deployment](docs/DEPLOYMENT.en.md) · [Testing](docs/TESTING.en.md)

A ROS 2 / PyQt5 workstation for GB/T charging research. It combines mobile navigation and recorded-route return with a Nova2 arm, a depth camera, ICP and seven-feature PnP.

**December 20, 2026** · [Jetson sources and assembly](patches/jetson/README.md#english) · [Validation](docs/VALIDATION.md) · [Changelog](CHANGELOG.md)

- **Base** — Preview lidar-assisted localization, limit approach speed near the station and review stopping position and heading.
- **Vision** — Inspect ICP points, V3 features and axes in the same view. If the home view fails, the linked workflow can move once and measure again after standstill.
- **Operator controls** — Connect, enable, disable and disconnect the arm from the panel. Docking, homing and recorded return remain separate decisions.

![Offline panel with two synthetic charging targets](docs/assets/panel-offline.png)

*Offline screenshot with a synthetic map. The public configuration disables base motion by default. This supervised research system has no unattended charging acceptance or GB/T certification.*

<details>
<summary>System modules and historical validation</summary>

![Robot modules and evidence categories](docs/assets/robot-overview.en.svg)

The diagram shows historical evidence. See [validation notes](docs/VALIDATION.md) for scope.

</details>

## Key technologies

| Module | Problem addressed | Evidence and current limits |
| --- | --- | --- |
| Base navigation | Nav2 and a shared map panel navigate to a charging point while recording a complete outbound route. | Historical field use; drivers, maps and navigation parameters are external. |
| Visual localization | Coarse ICP followed by stable V3 RGB PnP provides camera alignment and gun prepose targets. | Successful stage logs exist; they do not establish insertion success. |
| Arm insertion | Each cycle binds the visual target to alignment, a 50 mm prepose and 75 mm linear insertion planning. | Final insertion needs separate approval. Joint arrival cannot confirm contact force, latching or charging. |
| Recorded-route return | Reversed measured poses within one raw-odometry session guide return instead of timed velocity replay. | User-reported success on earlier versions; current revision pending, with no new-obstacle detection. |
| Control and diagnostics | One velocity arbiter, backend leases, fresh feedback and cancellation state coordinate command sources. | Synthetic and offline Qt regression; independent emergency stop remains necessary. |
| Model and planning | Explicit models and execution-disabled MoveIt wrappers support model and planning inspection. | Original Nova2 models, MoveIt, execution adapter and project simulation are included; runtime acceptance is pending and the separate Gazebo package is absent. |

## Quick start

With system Python, PyQt5, NumPy, Pillow and PyYAML installed, run from the repository root:

```bash
bash start.sh --offline
```

The preview does not connect to hardware; no field maps are bundled. Use `bash tests/run_arm.sh` for static and synthetic arm checks (system Python and NumPy), and `bash tests/run_local.sh` for workstation regression (also requires ROS 2 Humble Python packages). [Testing guide](docs/TESTING.en.md)

Read the [deployment guide](docs/DEPLOYMENT.en.md) and [robot recovery guide](docs/本车恢复说明.md) before integration. Public panel configuration stays `disabled` and `commissioned=false`. Original arm sources, DOBOT dependencies, the template and robot-specific calibration are in `robot_originals/`. Install ROS, camera drivers and Python dependencies separately; configure base drivers, maps and navigation parameters for the actual device. See [environment requirements](robot_originals/ENVIRONMENT.md).

## How to use

1. **Preview:** extract the repository, install system Python with PyQt5, NumPy, Pillow and PyYAML, then run `bash start.sh --offline` from its root.
2. **Prepare hardware:** follow the [environment notes](robot_originals/ENVIRONMENT.md) for ROS 2 Humble, camera and drivers; use the [recovery guide](docs/本车恢复说明.md) for the original arm files, template and calibration. Public configuration disables hardware motion by default.
3. **Operate the panel** — Select a map and station, verify localization and start the outbound trip. After standstill and recording, choose return or operate the arm. Linked operation needs the [matching overlay](patches/jetson/README.md#english) and local camera identity.
4. **Arm and simulation:** use `charge_robot test` / `charge_robot home` on the configured original robot; use `charging_dock_sim` for the separate MoveIt/RViz planning demo. Commands are in the [complete usage guide](docs/HOW_TO_USE.en.md).

**For another coding agent:** start with [AGENTS.md](AGENTS.md), then the [development guide](docs/DEVELOPMENT.md). They map source ownership, originals versus adapted copies, compatibility entries, focused tests and current validation limits without requiring chat history.

## Demo video

**Demo video to be added.**

## Module details and workflows

<details>
<summary>Base, return and control: operation choices and boundaries</summary>

## Workflow

The panel has three independent sections: maps/targets/manual control, localization/outbound/return, and arm tools. Arm success is not a prerequisite for return.

```mermaid
flowchart LR
  A[Map and charging target] --> B[Localize]
  B --> C[Navigate and record]
  C --> D[Arrive completely and stop]
  D --> E[User chooses]
  E --> F[Panel test]
  E --> G[Independent home]
  E --> H[Click to return]
  H --> I[Recorded origin]
```

Cancelled outbound runs are not eligible return records. Return tracks reversed poses within the same raw-odometry session using linear/angular commands; it is not timed command replay. Ordinary stop cancels intent without automatically resuming old tasks.

## Architecture

```mermaid
flowchart TB
  UI[PyQt5 panel] --> BR[ROS bridge and backend state]
  BR --> NAV[External Nav2]
  BR --> REC[Raw recording and return tracker]
  NAV --> ARB[Velocity arbiter]
  REC --> ARB
  ARB --> DRIVER[External gated driver and watchdog]
  DRIVER --> BASE[Mobile base]
  BASE --> RELAY[Raw odometry relay]
  RELAY --> REC
  UI --> TERM[Independent test / home terminals]
  TERM --> ARM[Owned charge_robot / ICP / V3 with external MoveIt]
```

</details>
<details>
<summary>Vision and arm: source scope and integration gaps</summary>

[robot_originals](robot_originals/README.md) contains 599 hash-verified field-original files: `charge_robot test/home`, ICP/V3, the socket point-cloud template, hand-eye calibration, home pose, tool compensation, project simulation and the current DOBOT driver/model/MoveIt dependencies. Original implementations replace the earlier reconstructed workflow. [arm_stack](arm_stack/README.md) is a path-adapted reading view; use `robot_originals/` for same-robot restoration. The panel calls separately deployed tools through independent terminals. [Environment and remaining validation](robot_originals/ENVIRONMENT.md)

</details>
<details>
<summary>test: ICP → camera alignment → V3 → prepose → insertion</summary>

With the base connected, the first panel confirmation covers up to one observation move, alignment and gun prepositioning. Required checks can stop the process at any stage. Standalone operation retains staged prompts. Neither mode starts Home or base return automatically.

```mermaid
flowchart TD
  A[Confirm linked test] --> B{Stable ICP at Home}
  B -->|Yes| C[Plan and execute camera alignment]
  B -->|No| D{Unique direction and valid path and clearance}
  D -->|No| X[Stop for operator review]
  D -->|Yes| E[Move once and repeat ICP at rest]
  E -->|Locked| C
  E -->|No lock| X
  C --> F[Stable seven-feature V3 pose]
  F --> G[Preposition gun and verify endpoint]
  G --> H[Plan 75 mm insertion]
  H --> I{Approve insertion}
  I -->|Approved and checks pass| J[Execute and verify joint arrival]
  I -->|Cancel| X
```

[December panel workflow](patches/jetson/README.md#english) · [November originals](docs/ARM_WORKFLOWS.en.md)

</details>
<details>
<summary>home: withdrawal and arm homing</summary>

`home` means the saved arm pose, not the base origin; failed withdrawal aborts normal homing.

```mermaid
flowchart TD
  H[charge_robot home] --> CONF[Operator confirmation]
  CONF --> Q{Insertion state}
  Q -->|Successful and unretracted| RET[Withdraw to pre-insertion pose]
  Q -->|Not inserted or already withdrawn| CLEAN[End vision/planning and read target/feedback]
  Q -->|Incomplete insertion| MAN[insert-back first or confirm fully withdrawn]
  MAN --> CLEAN
  RET -->|Success| CLEAN
  RET -->|Failure| STOP[Abort normal homing]
  CLEAN --> AT{Already within home tolerance?}
  AT -->|Yes| OK[Home confirmed]
  AT -->|No| CHECK[Check enable, alarms and MovJ service]
  CHECK --> MOVE[Send one MovJ and wait for actual arrival]
  MOVE --> OK
```

[逐步说明 / Step-by-step guide](docs/ARM_WORKFLOWS.en.md)

</details>
<details>
<summary>Model and planning: external dependencies and validation limits</summary>

## Simulation and planning

```mermaid
flowchart LR
  U[Explicit local URDF] --> M[Restored model display]
  J[Existing real or isolated test joint feedback] --> M
  M --> V[RViz model and TF]
  D[Included DOBOT Nova2 MoveIt configuration] --> P[Plan-only entry: execution disabled]
  P --> R[Plan for inspection]
  G[Project charging_dock_sim] --> S[ROS 2 planning demo and RViz]
```

The bundle includes the original model launch, Nova2 URDF/SRDF/meshes, MoveIt configuration, execution adapter and project `charging_dock_sim`. Robot-specific hand-eye calibration is in `robot_originals/`. The simulation example uses a distinct 35 mm insertion setting; the real arm toolchain uses 75 mm. The separate `dobot_gazebo` physics package is absent, and no simulation was built or run during publication. Original Dobot notices are preserved. Missing field Git metadata prevents identifying the whole vendor snapshot as one upstream commit. See [upstream audit](arm_stack/DOBOT_DEPENDENCY.md) and [environment notes](robot_originals/ENVIRONMENT.md).

</details>

## Repository guide

| Path | Contents |
| --- | --- |
| `src/charging_robot/` | Six packages: `ui`, `navigation`, `returning`, `arm`, `control`, `shared` |
| [patches/jetson/](patches/jetson/README.md#english) | December arm and vision overlay, checksums and offline assembly |
| [robot_originals/](robot_originals/README.md) | 599 field-original files, calibration/template, DOBOT dependencies, hashes and restoration tool |
| [arm_stack/](arm_stack/README.md) | Source reading view derived from arm, vision and simulation originals, with provenance |
| [native/](native/driver-watchdog/README.md) | Owned raw-odometry relay, command watchdog and PTY tests |
| [docs/](docs/README.md) | Architecture, workflows, deployment, testing, dependencies and evidence |
| [config/](config/README.md) · [examples/](examples/nav2.placeholder.yaml) | Disabled public configuration and a navigation-rejected placeholder |
| [tests/](tests/README.md) | Workstation regression, synthetic archive tests and separately isolated ROS integration |

The original launch entries remain. The [source mapping](docs/source-layout.json) includes preview, localization and parking checks.

## Validation and licensing

[Validation notes](docs/VALIDATION.md) distinguish historical field evidence, user reports and current offline checks. Source inclusion and passing software tests are not hardware acceptance. Raw odometry cannot eliminate wheel slip; return cannot detect new obstacles. Healthy backend control may continue during a GUI stall, requiring independent emergency stop.

Project-owned application code and original SVG diagrams use [MIT](LICENSE); the original project simulation retains Apache-2.0. Bundled DOBOT originals retain the Dobot LICENSE and package-level declarations. PyQt and mapping dependencies retain their own terms. Robot-specific calibration/configuration is published with the owner’s authorization; passwords, keys, unrelated runtime logs and actual navigation maps/routes are excluded. [Third-party notices](THIRD_PARTY_NOTICES.md) · [Dependency audit](docs/DEPENDENCIES.md)

[Contributing](CONTRIBUTING.en.md) · [Changelog](CHANGELOG.md) · [Source provenance](docs/source-manifest.json)

## Complete system download scope

The download covers this entire repository: mobile-base panel, maps/targets, navigation and recorded-route return, arm test/home, ICP/V3, template and robot-specific calibration, DOBOT models/MoveIt, project simulation and documentation. It is a complete repository source bundle, not an arm-only archive or OS image. Install external dependencies as documented; the separate Gazebo physics package is not included.
