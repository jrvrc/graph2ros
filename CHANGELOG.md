# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Unitree G1 23-DoF humanoid example (`examples/unitree_g1`) validated against
  `unitree_ros` `g1_23dof_mode_10.urdf`, with rendered robot PNG and DOT graph SVG.
- Unitree Go2 quadruped example (`examples/unitree_go2`) validated against
  `unitree_ros` `go2_description.urdf` (42 links, 41 joints), with rendered
  robot PNG and DOT graph SVG.
- AscTec Hummingbird quadrotor example (`examples/asctec_hummingbird`) validated
  against `rotors_simulator` `hummingbird_base.xacro` (7 links, 6 joints,
  4 continuous rotors), with rendered robot PNG and DOT graph SVG.

## [0.1.0] - 2026-12-20

Initial public release.

### Added

- Pure-Python compiler that parses Graphviz DOT through the external
  `dot -Tjson0` subprocess, resolves a built-in Device Catalog deep-merged with
  optional user catalogs, validates syntax/semantics, and serializes a typed
  `RobotGraphIR` (`robot_manifest.json`).
- Strict semantic validation for node kinds, frames, kinematic parents,
  spatial vectors, QoS/`msg_type` compatibility, and actuator control edges
  (`graph2ros validate --strict` treats warnings as errors).
- Static ROS 2 artifact generation: URDF/Xacro, `ros2_control` controller YAML,
  per-node `ros__parameters` YAML, and standard Python launch files, while
  preserving unknown DOT attributes in IR props.
- `robot.rviz` generation with automatic Fixed Frame selection, QoS-matched
  topic displays (`LaserScan`, `Image`, `Map`, `Odometry`), and documented
  omission of `sensor_msgs/msg/Imu`.
- `--ros-pkg` option generating a REP-144-validated `ament_cmake` package
  scaffold (`package.xml`, `CMakeLists.txt`, `urdf/`, `config/`, `launch/`,
  `rviz/`) with inferred `<exec_depend>` entries and an optional `use_rviz`
  launch argument.
- `--gz-bridge` option generating a modern Gazebo Sim `ros_gz_bridge`
  array-of-maps YAML config with an always-present `/clock` entry,
  deduplicated topics, `gz_topic`/`gz_direction` overrides, and warnings for
  unmapped message types.
- `import-urdf` command for importing URDF and `.xacro` descriptions (external
  `xacro` subprocess) into DOT, preserving visual geometry/meshes, masses,
  joints, limits, `<ros2_control>` interfaces, and kinematic structure.
- Typed `ReconcilePlan` diff between DOT/manifest snapshots plus a lazy,
  optional ROS 2 reconciler and executors in `graph2ros.ros` (controller,
  managed-node, component-container, parameter, TF, and robot-description
  updates) that keep the core compiler free of ROS 2 runtime imports.
- Typer-based CLI with `validate`, `build`, `diff`, `import-urdf`, `render`,
  `schema`, and `--version` commands.
- Validated open-source robot examples (`ros2_control` DiffBot, TurtleBot3
  Waffle Pi, UR5e), rendered documentation assets, natural-language authoring
  guide, and Apache-2.0 attribution (`LICENSE`, `NOTICE`,
  `THIRD_PARTY_LICENSES.md`).
