# Architecture and boundaries

[中文](ARCHITECTURE.md)

The base records the outbound trip independently of arm operations. Arrival starts no arm task. A completed record can be used for a supervised return after manual release, subject to current control and session checks.

`ui` renders Qt views. `control/ros_bridge.py` handles ROS callbacks and backend control with arbitration and leases. `returning` manages source identity, sessions, complete records and reverse pose tracking. Raw odometry is driver-integrated feedback, not independent ground truth. Cancellation and stale callbacks must not resurrect motion.

The [December Jetson workflow](../patches/jetson/README.md#english) pairs the Qt panel with separately deployed arm tools. `arm/view_base.py` checks parking feedback, `arm/arm_approval.py` binds approval to a single terminal, and `ui/camera_page.py` reads local preview frames. ICP and V3 share the camera in sequence. Panel test starts no arm RViz. Insertion needs its own confirmation.

Implementations live in `src/charging_robot`. Root app, arbiter, arm terminal, docking console and navigation launch files remain compatibility entry points. Internal imports use full package names; development scripts use `PYTHONPATH="$PWD/src"`. Arbitrary old short module imports are not a supported compatibility API.

`charging_robot.paths.PROJECT_ROOT` keeps configuration, logs, maps and native binaries at their original repository-relative locations. Environment variables are unchanged. The source manifest preserves field baseline hashes separately from reorganized public hashes.

Ordinary stop cancels intent without a new software lock; actual arbiter faults still require handling. Return targets 0.15 m/s with a 0.4 m/s feedback bound. Recorded-route mode has no legacy one-shot 4 m/90 s authorization, but retains route-dependent watchdogs and output limits. Removing uncalibrated curvature classification does not remove these controls.

GUI stalls do not necessarily stop healthy backend autonomous control. Hardware emergency stop is independent. Offline tests do not establish stopping distance, obstacle detection or electrical charging safety.
