# Deployment

## December integration

Use the [December Jetson workflow](../patches/jetson/README.md#english) with matching sources. Set `CHARGING_CAMERA_SERIAL` locally before starting the panel. Lidar-assisted localization uses SciPy. Nav2 needs planner `GridBased`, controllers `ChargeApproach` and `FollowPath`, and goal checkers `charge_goal_checker` and `goal_checker`. The two behavior trees in `config/` select the corresponding pairs.

The optional navigation-only wall layer requires the separately installed `charging_wall_layer::WallBand` plugin under `wall_overlay/` and a local `config/wall_band.json`. The site profile, maps and proprietary plugin are excluded. A profile pairs the map fingerprint `map_sha256` with `rectangles_m`, a list of horizontal 5 cm cell runs given as [left, bottom, right, top] in map metres. An absent profile or different map has no added band. Original scan matching and recorded return do not use this layer.

Use the 599 hash-verified field originals in `robot_originals/` for same-robot restoration. `arm_stack/` is a path-adapted reading view, and originals replace the earlier reconstructed implementations. The panel calls separately deployed arm tools. Complete source inclusion does not establish a configured or accepted runtime. Start with [How to use](HOW_TO_USE.en.md).

[中文](DEPLOYMENT.md)

Use a ROS 2 Humble environment with PyQt5, NumPy, Pillow, PyYAML and gnome-terminal. Dependency versions in [DEPENDENCIES](DEPENDENCIES.md) are historical observations, not a reproducible lockfile.

For a disconnected UI preview run `bash start.sh --offline`. `robot_originals/` includes the arm/vision toolchain, current DOBOT sources/models/configuration, project simulation, template and authorized robot-specific calibration. Hardware use still needs base/lidar drivers, navigation parameters, maps, ROS/camera/Python dependencies and workspace builds. See [environment notes](../robot_originals/ENVIRONMENT.md).

| Variable | Meaning |
| --- | --- |
| CHARGING_ROBOT_SETUP | Reviewed robot workspace setup.bash |
| CHARGING_GATED_DRIVER_PREFIX | Installation prefix of the reviewed gated base driver |
| CHARGING_NAV2_PARAMS | Reviewed local Nav2 YAML |
| CHARGING_DOCKING_COMMAND | External executable path; test/home are passed as arguments; default ~/bin/charge_robot |
| CHARGING_NAV_RVIZ_CONFIGS | Optional colon-separated absolute navigation RViz config paths |

Build the raw relay following [raw odometry documentation](RAW_ODOM_RETURN.md). Integrate the separately supplied driver against the [watchdog contract](../native/driver-watchdog/README.md); the stock vendor driver is not a substitute. The placeholder Nav2 YAML is deliberately rejected for navigation.

Public `config/return_commissioning.json` stays disabled and uncommissioned. A single boolean does not establish hardware acceptance. Review exclusive command ownership, source/session identity, disconnect behavior and controlled short returns on the actual platform. The repository has no automatic hardware deployment/enabling script.

After external integration and acceptance, `bash start.sh` opens the live workstation: buttons can start services and motion. Never use that command as an offline preview. Keep field runtime data and credentials outside version control. Source reorganization is local-only until separately deployed and accepted.

Arm tool completion does not establish physical insertion, lock engagement or electrical charging. Recorded routes do not detect new obstacles. GUI stop is unavailable if the GUI stalls; independent emergency stop remains necessary.
