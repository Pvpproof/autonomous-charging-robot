# System architecture · From the map to the inlet

[Home](../README.en.md) · [中文](ARCHITECTURE.md) · [How to use](HOW_TO_USE.en.md) · [Validation](VALIDATION.md)

**Map localization** tells the base where to park. **Wrist vision** locates the inlet relative to the connector. **Raw odometry** records the route the base followed. They answer different questions. For example, the base can stop at the same map coordinates after the inlet has moved a few centimeters. The arm still needs a new measurement.

This guide covers the [panel](../src/charging_robot/) and [Jetson overlay](../patches/jetson/README.md#english) as of December 29, 2026. The diagram shows a commissioned installation. The [public configuration](../config/return_commissioning.json) ships with `profile=disabled` and `commissioned=false`.

![The panel connects Nav2, recorded return and arm tools. One arbiter controls base motion. A standstill check gates linked test.](assets/system-architecture.en.svg)

[Full-size diagram](assets/system-architecture.en.svg) · Follow solid arrows for requests and commands, dashed arrows for feedback. The upper paths control the base. The lower path controls alignment. The panel continues checking standstill during the handoff.

[Approach](#outbound) · [Standstill](#parking) · [Vision and insertion](#vision) · [Return](#return) · [Interfaces](#interfaces) · [Source versions](#source)

## One supervised cycle

This example uses panel `test` with a connected base. Each step assumes its own checks pass. A base-only trial can skip the entire arm branch.

```mermaid
sequenceDiagram
    actor O as Operator
    participant P as Panel and ROS bridge
    participant B as Base and Nav2
    participant A as Vision and arm
    O->>P: Start station trip
    P->>B: Goal and recording
    B-->>P: Odometry and result
    P->>P: Check stop and route
    opt Operator selects linked docking
        O->>P: Approve this test
        P->>A: Reserve base and provide standstill proof
        A->>A: ICP, one optional move
        A->>A: Align, then run V3
        A-->>P: Reach prepose and request insertion
        alt Separate approval and checks pass
            O->>P: Confirm insertion
            P->>A: Authorize this plan
            A-->>P: Report result and joint arrival
        else Cancelled or rejected
            P-->>O: No insertion
        end
        O->>P: Select Home separately
        P->>A: Check state and withdraw if needed, then home
    end
    opt Valid route and base available
        O->>P: Request return
        P->>B: Track reversed poses
        B-->>P: Odometry and stop status
    end
```

Mapping, device setup and manual fault handling are omitted. Arrival starts no arm task. A tool exiting does not trigger `Home`, and homing does not trigger base return. A failure leaves subsequent steps unverified.

<a name="outbound"></a>
## 1. Navigate on the map, record a separate track

1. **Localize.** The operator selects a map and a staging pose. At rest, optional [localization assistance](../src/charging_robot/navigation/localization_assist.py) samples three of the last five laser scans and checks a candidate pose against the map. The operator reviews the [preview](../src/charging_robot/ui/assist_ui.py) before applying it.
2. **Navigate.** The [panel](../src/charging_robot/ui/app.py) opens a recording session. The [ROS bridge](../src/charging_robot/control/ros_bridge.py) sends a `NavigateToPose` goal in the `map` frame. A [free map goal](../config/navigate_map.xml) and a [station goal](../config/navigate_charge.xml) have separate behavior trees. The station tree selects `ChargeApproach` and `charge_goal_checker`.
3. **Approach.** The [station speed cap](../src/charging_robot/navigation/station_parking.py) decreases with remaining map distance from 0.25 m/s at 85 cm to 0.09 m/s at 25 cm. The [arbiter](../src/charging_robot/control/control_arbiter.py) blocks reverse commands on this approach. Actual speed must be read from feedback.
4. **Finish the record.** The [recording session](../src/charging_robot/returning/raw_odom_mode.py) distinguishes navigation success, measured standstill and eligibility for return. The station report resolves the estimated offset along and across the target heading and reports yaw error. Its 10 cm and 6° references describe a map estimate. They cannot measure the physical gap between connector and inlet.

An optional [wall keep-out band](../src/charging_robot/navigation/wall_band.py) is tied to a map fingerprint and constrains navigation. The saved map, AMCL and assisted scan matching keep the observed wall geometry. Site coordinates and the required costmap plugin stay local.

<a name="parking"></a>
## 2. Why keep checking the base after arrival?

**Arrival is an event. Standstill needs current evidence.** The [arm controls](../src/charging_robot/ui/arm_tools_ui.py) wait for an active trip to finish recording. For a linked `test`, the panel reserves the base against navigation, keyboard and return control, then starts the tools in a [separate terminal](../src/charging_robot/arm/arm_tool_terminal.py).

[Standstill verification](../src/charging_robot/arm/view_base.py) binds the invocation to the arbiter state, odometry and raw odometry. It first requires at least two seconds of continuous standstill. At each check, the age of a reading includes the time the snapshot has spent waiting to be used.

A reading already 186.4 ms old when sampled reaches 251.8 ms after another 65.4 ms. It is too old to authorize motion. This alone does not establish that the base moved.

Before an observation move, camera alignment or connector prepositioning, a linked test can wait for a **new** snapshot. The deadline is 500 ms from the oldest feedback, or up to 1 s when the [arbiter](../src/charging_robot/control/control_arbiter.py) independently tracks an uninterrupted stop across raw odometry, ordinary odometry and output commands. The panel rechecks position, source, authority and the pending step. It can proceed only with fresh feedback within 250 ms. Changes in motion or ownership and broken continuity invalidate the check. The waiting rule does not apply during motion or to insertion.

| Signal | What it establishes | Inspect |
| --- | --- | --- |
| ICP locked | A pose candidate passed visual checks | [Lock and recheck](../patches/jetson/nova2_tools/view_trial.py) |
| Standstill proof revoked | A parking condition or timing check failed. The old snapshot cannot authorize continuation | [Feedback age and session](../src/charging_robot/arm/view_base.py) |
| Trajectory goal rejected | The execution adapter declined the planned goal | [Trajectory adapter](../robot_originals/nova2_ros2_ws/src/dobot_ros2_v4/dobot_moveit/dobot_moveit/action_move_server.py) |
| Tool returned | The process ended. Arm pose and base ownership still need verification | [Panel tool state](../src/charging_robot/ui/arm_tools_ui.py) |

An ordinary stop cancels current base intent. Recovery never resumes an old task automatically. An arbiter fault, an arm stop latch and visual lock have separate meanings. Backend control can continue through GUI stalls. The base software stop controls only the base.

<a name="vision"></a>
## 3. One camera, first the rim and then the seven holes

### Find a usable view from Home

[ICP](../patches/jetson/charging_socket_vision/test_vision_1217/socket_pose.py) combines the D-shaped rim with depth geometry. A stable estimate at Home skips the observation move. If the lock repeatedly drops before dispatch, a consistent view of the same inlet can reopen the observation decision. One missed frame cannot trigger motion.

1. **Choose the view once.** The [selector](../patches/jetson/nova2_tools/view_scan.py) first uses the rim. If incomplete, the contact pattern and local depth can help choose a direction. A dark patch alone cannot supply an insertion pose.
2. **Recheck the planned view.** The arm may move forward-left, straight or forward-right. [Routes](../patches/jetson/nova2_tools/view_path.py) travel 50–130 mm along the camera axis with up to 40 mm of lateral travel. Fresh frames must confirm a unique target, position, depth and framing on the chosen route. Feedback, path and clearance checks still apply.
3. **Observe at rest.** ICP pauses during motion. Depth and feedback checks remain active. Once stationary, the linked test waits up to 20 seconds and proceeds as soon as the lock is stable. An unsuccessful attempt ends without another move or automatic homing. If a coverage fault stops motion, a short stationary depth check may follow for diagnosis only. It cannot clear the stop latch or resume the move.

### From measurement to executable trajectory

| Stage | Input and output | What blocks progression |
| --- | --- | --- |
| [ICP alignment](../patches/jetson/nova2_tools/plan_camera_pre_align_nearest_ik.py) | Combine the inlet pose in camera coordinates, hand-eye calibration and current joints to plan the camera viewpoint | Unstable measurement, no acceptable plan or unverified execution |
| [V3 refinement](../patches/jetson/charging_socket_vision/pnp_live_test_20261023_M07DN5/pnp_live_rgb_v3/live_core.py) | Once ICP releases the camera, solve PnP from seven holes in RGB images. Recovered detections need confirmation on fresh frames | Failed handoff, stale measurement, invalid geometry or working distance |
| [Connector prepose](../patches/jetson/nova2_tools/plan_charging_gun_prepose.py) | Freeze the current V3 target and apply the tool center point and compensation to plan a nominal 50 mm standoff | Wrong cycle, mismatched start or failed endpoint check |
| [Axial insertion](../patches/jetson/nova2_tools/plan_insertion_cartesian.py) | Plan a separate 75 mm Cartesian line from the verified prepose. Submission requires [separate approval](../patches/jetson/nova2_tools/panel_steps.py) | Incomplete path, declined or expired approval, invalid feedback |

[Stable pose selection](../patches/jetson/nova2_tools/stable_pose_selection.py) counts distinct measurements. The three stages use different criteria.

| Stage | Required evidence |
| --- | --- |
| ICP at Home | At least 6 measurements spanning at least 0.7 s. The initial observation window is up to 4 s. |
| ICP after a viewpoint change | Within 3 s, 7 complete measurements must agree pairwise within 3 mm and 3°. Gaps between measurements are limited to 1 s and between processed frames to 0.4 s. Short gaps in rim or depth data may be skipped under consistency checks. Missing or unconfirmed poses never count. |
| V3 before connector planning | At least 15 measurements over at least 1 s. The first fresh, matched, valid pose binds the current stream. A later source change stops collection. |

For a direct lock at Home, the public candidate rechecks the same camera session after the arm pose query. Only an inlier acquired since planning began can supply the target. This change has [offline coverage only](VALIDATION.md#panel-1229).

After the move, the seven measurements serve as a reference. The planner checks at least two recent measurements and chooses a fresh measurement acquired after planning began. It also checks for changes during the arm pose query. A previous lock alone cannot supply the target. These limits describe consistency. Absolute docking accuracy requires independent measurements.

**Who can dispatch motion?** Initial approval in the [linked workflow](../patches/jetson/nova2_tools/charge_robot.sh) covers at most one observation move, camera alignment and prepositioning. The [executor](../patches/jetson/nova2_tools/execute_pending_trajectory.py) checks the actual start, robot feedback and current authorization before submitting a trajectory to Nova2. The insertion decision applies to one plan in the current cycle. Standalone `test` retains staged terminal confirmations.

**What does Home do?** The operator requests it separately. When the record confirms a successful insertion without withdrawal, the tool first [retraces the insertion](../patches/jetson/nova2_tools/retract_inserted.py), then [returns to the initial arm pose](../patches/jetson/nova2_tools/return_to_initial_pose.py). Failed withdrawal blocks normal homing. An uncertain insertion state needs on-site attention. The camera has a blind spot below the lens. Joint position cannot establish contact force, latching or electrical engagement.

<a name="return"></a>
## 4. Follow the track the base actually took

The wheels can deviate from the Nav2 plan. A [raw odometry relay](../native/raw_odom_relay.cpp) reads pose and velocity from the driver's `/odom` and preserves source and timing information. Only a complete, valid trip that ends at rest can produce a return candidate. Cancelling the trip cannot produce one.

The operator can skip docking and request return directly. After arm use, stow the arm and release the base first. The [return controller](../src/charging_robot/returning/raw_odom_mode.py) reverses the recorded pose order and recomputes linear and angular velocities from current feedback. Wheel slip can bias driver integration. Timed playback of the original commands could not correct that error.

Recorded-route mode binds a run to its route. The 0.15 m/s return target and 0.4 m/s feedback limit serve different purposes. Route-dependent time, distance, deviation and progress checks remain active. A changed odometry session invalidates direct reuse of the old track. **Return has no automatic rear obstacle detection** and requires on-site supervision. [Implementation notes in Chinese](RAW_ODOM_RETURN.md)

<a name="interfaces"></a>
## 5. Interfaces between processes

| Interface | Direction | Purpose |
| --- | --- | --- |
| `/scan`, `/odom` | Lidar and driver → ROS bridge | Scan and odometry feedback |
| `/charging_control/raw_odometry` | Raw relay → bridge and arbiter | Source, timing and session checks for recording and tracking |
| `/charging_control/navigation`, `/charging_control/authority` | Nav2 and control bridge → arbiter | Navigation velocity and control authority respectively |
| `/charging_control/chassis`, `/charging_control/status` | Arbiter → driver and panel | Final velocity command and arbitration state. Publication alone does not verify wheel motion |
| Local terminal and invocation files | Panel ↔ arm tools | Bind the invocation, cycle, plan and decision. Arm processes use localhost ROS domain 67 |
| `/nova2_group_controller/follow_joint_trajectory` | Executor → Nova2 adapter | Submit joint trajectories and check acceptance and completion |
| Unix datagrams | [Preview sender](../patches/jetson/charging_socket_vision/panel_camera_feed.py) → [camera page](../src/charging_robot/ui/camera_page.py) | Display the active stage and axes. Preview has no control authority. Linked test needs no arm RViz |

See the [launch file](../src/charging_robot/navigation/navigation_launch.py) for remapping and the [arbiter node](../src/charging_robot/control/control_arbiter_node.py) for subscriptions and outputs. [Backend leases](../src/charging_robot/control/run_lease.py) and the [driver watchdog](../native/driver-watchdog/README.md) operate separately from panel rendering.

<a name="source"></a>
## 6. Which source tree to read

| Directory | Contents |
| --- | --- |
| [src/charging_robot](../src/charging_robot/) | Current UI, navigation, control, return, arm integration and shared modules |
| [robot_originals](../robot_originals/README.md) | 599 files captured November 9, 2026, including templates, calibration, DOBOT dependencies and simulation. See the [original workflow](ARM_WORKFLOWS.en.md) |
| [patches/jetson](../patches/jetson/README.md#english) | December overlay replaces 27 files and adds 20, producing 619 files with the originals. The overlay alone lacks dependencies |
| [arm_stack](../arm_stack/README.md) | Adapted reading copy. Use the originals for same-robot restoration and add the overlay for linked features |

Root-level `app.py`, `control_arbiter_node.py`, `arm_tool_terminal.py`, `docking_console.py` and `navigation.launch.py` preserve launch compatibility. Import implementations by their full package names. [Project paths](../src/charging_robot/paths.py) resolve configuration, maps, logs and native tools from `PROJECT_ROOT`. [Layout](source-layout.json) · [Provenance](source-manifest.json) · [Development and testing](DEVELOPMENT.md)

Model viewing and planning-only demonstrations use a separate scenario. The project `charging_dock_sim` example uses 35 mm, while the hardware workflow plans 75 mm. The separate `dobot_gazebo` physics package is absent. [Model provenance](../arm_stack/DOBOT_DEPENDENCY.md) · [Environment notes](../robot_originals/ENVIRONMENT.md)
