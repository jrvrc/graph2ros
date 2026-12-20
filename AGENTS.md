# graph2ros — Agent and Contributor Guide

`graph2ros` compiles declarative Graphviz DOT robot descriptions into a
validated Graph IR (`robot_manifest.json`), generates static ROS 2 artifacts
(URDF/Xacro, `ros2_control` YAML, node parameter YAMLs, launch files), and can
compute/apply live reconcile plans against a running ROS 2 system.

## Ground rules

- License: Apache-2.0. Keep `LICENSE`, `NOTICE`, and `THIRD_PARTY_LICENSES.md`
  accurate.
- Dependencies: permissive only (`Apache-2.0`, `MIT`, `BSD-2-Clause`,
  `BSD-3-Clause`, `ISC`, `PSF-2.0`). Never add GPL/AGPL/LGPL/SSPL code or
  dependencies.
- Graphviz is an **external CLI subprocess only** (`dot -Tjson0`, `dot -Tsvg`),
  licensed EPL-2.0. Never vendor Graphviz or link its C libraries. Never write a
  custom DOT parser.
- Keep the core compiler (`graph2ros.*` excluding `graph2ros.ros`) pure Python
  with no ROS 2 imports. All `rclpy` and ROS 2 message/service imports live in
  `src/graph2ros/ros/` and must be lazy.
- Never silently drop DOT attributes: unknown attributes are preserved in
  `NodeIR.props` / `EdgeIR.props`.
- Never swallow errors from `dot`, YAML loading, generation, or ROS 2 services.
- Keep functions small, typed, and documented. Run `ruff check .`, `mypy src`,
  and `pytest` before finishing a change.

## DOT conventions

- `digraph <robot_name> { ... }`; optional `subgraph cluster_*` groups are
  preserved as `NodeIR.group` (never confused with kinematic `parent`).
- Nodes carry `kind`, optional `parent`, `frame`, `xyz`, `rpy`, `axis`, `box`,
  `mass`, `pkg`, `exec`, `managed`, and arbitrary custom attributes.
- Directed edges are routing/control connections. Topic edges can override
  `port`, `topic`, `msg_type`, and `qos` directly. Edges targeting actuator
  (`ros2_control`) inputs such as `motor` `velocity` are hardware control
  interfaces, not DDS topics.
- Actuator control edges need no `msg_type`.

## Architecture

- `dot_loader.py`: subprocess wrapper around `dot -Tjson0` and JSON graph
  normalization (clusters, `_gvid` resolution, layout-key filtering).
- `ir.py`: Pydantic Graph IR (`NodeIR`, `PortIR`, `EdgeIR`, `RobotGraphIR`).
- `catalog.py`: built-in + user Device Catalog deep merge and node/edge resolver.
- `validator.py`: semantic checks (kinds, frames, parents, vectors, QoS/msg).
- `generator.py` + `templates/`: deterministic static artifact generation.
- `diff.py`: pure-Python typed `ReconcilePlan` between IR snapshots.
- `ros/`: optional runtime reconciler and executors (`rclpy` lazy imports).
