# graph2ros

`graph2ros` compiles a declarative **Graphviz DOT** description of a robot into
a validated **Graph IR** (`robot_manifest.json`), generates standard **ROS 2**
artifacts, and computes/applies **live reconcile plans** between two snapshots.

- **Static generation:** URDF/Xacro, `ros2_control` YAML, per-node parameter
  YAMLs, and a standard ROS 2 Python launch file.
- **Dynamic wiring:** typed `ReconcilePlan` diff plus an optional ROS 2
  reconciler node and executor adapters.
- **License:** [Apache-2.0](LICENSE). See [NOTICE](NOTICE) and
  [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).
- **Pure-Python core:** the core compiler and tests require **no ROS 2
  installation**. ROS 2 imports live only in `graph2ros.ros` and are lazy.

## External requirement: Graphviz CLI

DOT parsing and SVG rendering are delegated to the external **Graphviz `dot`**
command-line tool (`dot -Tjson0` and `dot -Tsvg`). Graphviz is licensed under
**EPL-2.0** and is invoked strictly as an external subprocess. No Graphviz
source code is vendored and no Graphviz C library is linked.

```bash
sudo apt-get install graphviz   # Debian/Ubuntu
dot -V
```

## Install

Requires Python >= 3.11 and the Graphviz CLI.

```bash
python -m pip install -e ".[dev]"   # core + pytest/ruff/mypy
```

The optional ROS 2 runtime layer (`graph2ros.ros`) uses system ROS 2 packages
(`rclpy`, `composition_interfaces`, `lifecycle_msgs`,
`controller_manager_msgs`, `rcl_interfaces`, `tf2_ros`, `geometry_msgs`,
`std_srvs`) supplied by the ROS 2 distribution, plus optionally
`automatika_ros_sugar` for its `ReplaceTopic` / `ChangeParameter` services.

## Quickstart

```bash
# Validate DOT against the built-in Device Catalog
graph2ros validate examples/diff_drive/robot.dot

# Validate with a user catalog deep-merged over the built-in catalog
graph2ros validate examples/diff_drive/robot.dot --catalog my_catalog.yaml

# Export the RobotGraphIR JSON Schema
graph2ros schema

# Build static artifacts into --out
graph2ros build examples/diff_drive/robot.dot --out build/diff_drive

# Render a DOT diagram to SVG through Graphviz
graph2ros render examples/diff_drive/robot.dot --out build/diff_drive/robot.svg

# Diff a manifest against a desired DOT/manifest snapshot
graph2ros diff build/diff_drive/robot_manifest.json examples/diff_drive/robot.dot
graph2ros diff build/diff_drive/robot_manifest.json desired.dot --output plan.json
```

`graph2ros build` writes:

```text
<out>/
├── robot_manifest.json      # serialized validated RobotGraphIR
├── robot.urdf.xacro         # links, joints, <ros2_control> blocks
├── controllers.yaml         # controller_manager + joint_state_broadcaster/diff_drive_controller
├── params/
│   ├── lidar_front.yaml     # per-node ros__parameters
│   └── ...
└── robot.launch.py          # standard ROS 2 Python launch with topic remappings
```

## Tested Open-Source Robots

Each example below is validated against an upstream open-source ROS 2 robot description (`xacro` expansion, kinematic/TF tree, `<ros2_control>` interfaces, and controllers). Click any robot name for its DOT source, parity notes, and attribution. Click a graph preview (or the link below it) to open the full-size SVG.

| Robot | `graph2ros` Graph (DOT → SVG) |
| :--- | :---: |
| **[`ros2_control` DiffBot](examples/ros2_control_diffbot/README.md)**<br>2WD diff-drive • mock hardware • Apache-2.0<br><br><img src="docs/assets/ros2_control_diffbot_robot.png" width="260" alt="ros2_control DiffBot"><br><sub>Rendered from upstream URDF visual primitives</sub> | <a href="docs/assets/ros2_control_diffbot_graph.svg"><img src="docs/assets/ros2_control_diffbot_graph.svg" width="540" alt="DiffBot DOT graph"></a><br>[View full-size SVG](docs/assets/ros2_control_diffbot_graph.svg) |
| **[TurtleBot3 Waffle Pi](examples/turtlebot3_waffle_pi/README.md)**<br>Diff-drive • LiDAR + IMU + Camera • Apache-2.0<br><br><img src="docs/assets/turtlebot3_waffle_pi_robot.png" width="260" alt="TurtleBot3 Waffle Pi"><br><sub>Rendered from upstream visual STL meshes</sub> | <a href="docs/assets/turtlebot3_waffle_pi_graph.svg"><img src="docs/assets/turtlebot3_waffle_pi_graph.svg" width="540" alt="TurtleBot3 Waffle Pi DOT graph"></a><br>[View full-size SVG](docs/assets/turtlebot3_waffle_pi_graph.svg) |
| **[Universal Robots UR5e](examples/ur5e/README.md)**<br>6-DoF arm • revolute chain + limits • BSD-3-Clause<br><br><img src="docs/assets/ur5e_robot.png" width="260" alt="UR5e 6-DoF arm"><br><sub>Rendered from upstream visual Collada meshes</sub> | <a href="docs/assets/ur5e_graph.svg"><img src="docs/assets/ur5e_graph.svg" width="540" alt="UR5e DOT graph"></a><br>[View full-size SVG](docs/assets/ur5e_graph.svg) |

The example robot PNGs were rendered locally with VTK from the expanded upstream
URDF **visual** geometry only — primitive visuals for DiffBot, visual STL meshes
for TurtleBot3, and visual Collada `.dae` meshes with their embedded material
colors for UR5e — using smooth normals, studio lighting, anti-aliasing, and a
soft ground shadow. No upstream URDFs, meshes, photos, or screenshots are
vendored; upstream collision geometry is not rendered. See
[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for upstream repository
attribution, pinned commits, and licenses. The documentation graph SVGs use an
explicit white background and dark text so they remain readable on GitHub light
and dark themes.

## DOT conventions

```dot
digraph diff_drive_bot {
  subgraph cluster_sensors {
    label="Sensors";
    lidar_front [
      label="Front LiDAR",
      kind="lidar",
      parent="base_link",
      frame="lidar_front",
      xyz="0.16,0.0,0.12",
      rpy="0.0,0.0,0.0",
      rate="10"
    ];
  }

  subgraph cluster_compute {
    teleop [kind="ros_node", pkg="teleop_twist_keyboard", exec="teleop_twist_keyboard"];
    diff_drive_ctrl [
      kind="ros_node",
      pkg="controller_manager",
      exec="spawner",
      controller_type="diff_drive_controller/DiffDriveController",
      wheel_separation="0.33",
      wheel_radius="0.05"
    ];
  }

  teleop -> diff_drive_ctrl [
    label="cmd_vel", port="cmd_vel",
    msg_type="geometry_msgs/msg/TwistStamped", qos="reliable"
  ];
}
```

- `digraph <robot_name>` is the robot name in URDF and manifests.
- `subgraph cluster_*` groups are organizational only and are preserved as
  `NodeIR.group`; they are distinct from kinematic `parent` references.
- Node attributes include `kind`, `parent`, `frame` (resolved to `frame_id`),
  `joint_name` (explicit URDF joint name; defaults to `<node>_joint`), `xyz`,
  `rpy`, `axis`, `box`, `mass`, `pkg`, `exec`, `managed`, plus arbitrary
  node parameters / custom attributes.
- URDF geometry supports `geometry="box"`, `"cylinder"`, `"sphere"`, and
  `"none"` (empty TF frame link). `radius`, `length`, and `box`/`size` size
  primitives; use `length` for cylinder height (`width` is a Graphviz layout
  attribute and triggers a validator warning). Revolute/prismatic joints accept
  `lower`, `upper`, `effort`, `velocity`, `damping`, and `friction` limits.
- Actuator `command_interfaces` / `state_interfaces` accept comma-separated
  lists (for example `position,velocity,effort`). Controllers are declared
  with `controller_type`; `controller_name` optionally overrides the generated
  controller name. `diff_drive_controller` infers wheels, wheel geometry, and
  `use_stamped_vel`; `joint_trajectory_controller` infers `joints` in kinematic
  chain order, `command_interfaces: [position]`, and
  `state_interfaces: [position, velocity]` from its control edges (or accepts
  explicit `joints`, `command_interfaces`, and `state_interfaces` overrides).
  Dotted controller parameters such as `linear.x.max_velocity` are emitted as
  nested ROS 2 YAML mappings in `controllers.yaml` and `params/*.yaml`.
- Unknown custom attributes are never dropped: they are preserved in
  `NodeIR.props` / `EdgeIR.props`. Non-structural node attributes also feed
  `NodeIR.params` for parameter YAML generation.
- `ros2_control` actuator edges target an actuator input interface, for example
  `diff_drive_ctrl -> wheel_left [port="velocity"]`. These are classified as
  `kind="control"` hardware interfaces and do **not** require a DDS `msg_type`.
- Topic edges resolve `msg_type`, `qos`, and `topic` from the source catalog
  port. Edge attributes override them directly, which is especially useful for
  `ros_node` edges without declared default ports. `port` is a logical source
  port name; subscriber-side remaps use `target_port="/image"` (or `remap`).
  When neither the catalog nor an edge supplies a topic, the default is
  `/<port>` (or `/<label>`).
- `kind="kinematic"` edges are visual-only structural links for Graphviz (for
  example `base_link -> shoulder_link [kind="kinematic", style="dashed"]`).
  They are preserved in the Graph IR but excluded from DDS remappings,
  `msg_type`/QoS validation, and `RewireTopic` reconcile actions.
- `qos` names must reference entries in the merged `qos_profiles` table;
  validation checks publisher/subscriber compatibility (for example a
  best-effort publisher with a reliable edge override is rejected).
- Spaces in attribute values are fine. Invalid DOT is reported with Graphviz's
  stderr and a non-zero exit code. Use `//` comments in DOT examples.

### Device Catalog

`src/graph2ros/builtin_catalog.yaml` defines `link`, `lidar`, `camera_rgb`,
`imu`, `motor`, `ros_node`, and `qos_profiles`. A user catalog YAML is
recursively deep-merged on top of the built-in catalog, so you can override
individual fields (e.g. a topic template or QoS depth) or add new kinds.

### Validation checks

`graph2ros validate` checks:

- unknown node kinds (unless `--allow-unknown-kinds` is passed)
- duplicate TF `frame_id` values
- missing/self-referential/cyclic kinematic `parent` references
- malformed spatial vectors (`xyz`, `rpy`, `axis`, `box`, URDF geometry vectors)
  and non-numeric URDF limits/geometry dimensions
- unknown QoS profile names and incompatible publisher/subscriber QoS
- mismatched `msg_type` values on topic edges
- actuator control interface targets
- TF authority conflicts: simultaneous `slam_toolbox` + `amcl` (`map -> odom`),
  and `diff_drive_controller` with odometry TF enabled alongside a
  `robot_localization` EKF (`odom -> base_link`)
- `Twist` vs. `TwistStamped` message consistency against
  `use_stamped_vel` / `enable_stamped_cmd_vel` on diff-drive, TurtleBot3, and
  Nav2 controller nodes (warns when the flag is omitted, errors on contradiction)
- invalid edge `port` values that look like remapped topic paths (leading `/`)
- cylinder nodes using `width` without `length` (Graphviz layout attribute typo
  warning)
- wheel side vs. REP-103 `+Y`-is-left axis mismatch (warning; suppress
  intentionally with `allow_rep103_mismatch="true"`)
- scientific-notation spatial vectors (`xyz`, `rpy`, `axis`, `box`, URDF
  dimensions) parse and validate cleanly

Warnings do not fail validation by default. Pass `--strict` to `graph2ros
validate` or `graph2ros build` to treat warnings as errors.

## Reconcile plans (`graph2ros diff`)

`diff.py` is pure Python and deterministic. Actions are phase-ordered:
`RewireTopic` disconnects → `UnloadNode` → `LoadNode` → `UpdateParams` →
`RestartNode` → `SwitchController` → `RewireTopic` connects/replacements →
`UpdateTF` → `UpdateRobotDescription`.

Action types:

- `LoadNode` / `UnloadNode`: composable node lifecycle changes
- `UpdateParams`: parameter change on a `managed="true"` node
- `RestartNode`: fallback for parameter/definition changes on non-managed nodes
- `RewireTopic`: connect/disconnect/replace topic or control wiring
- `SwitchController`: controller load/unload/reconfigure
- `UpdateTF`: static transform add/update/remove
- `UpdateRobotDescription`: regenerated URDF/description for physical changes

## Optional ROS 2 runtime reconciler

The runtime package `graph2ros.ros` never imports `rclpy` at module import time.
It provides:

- `Executor` protocol and dry-run `LoggingExecutor`
- `ComponentContainerExecutor` (`composition_interfaces` LoadNode/UnloadNode)
- `ControllerManagerExecutor` (`controller_manager_msgs`)
- `ManagedNodeExecutor` (lifecycle transitions + sugarcoat-compatible
  `<node>/change_topic` ReplaceTopic and `<node>/update_config_parameter`
  ChangeParameter services)
- `TFAndDescriptionExecutor` (`/tf_static` and `/robot_state_publisher`
  `robot_description` parameter)
- `Reconciler` / `ReconcileSession` (pure Python, file-watching logic) and
  `create_reconciler_node` (ROS 2 node watching a manifest or DOT file)

Inside a sourced ROS 2 environment:

```bash
python -m graph2ros.ros.reconciler path/to/robot.dot --poll-interval 1.0
python -m graph2ros.ros.reconciler path/to/robot_manifest.json --dry-run
```

The watcher reloads only when file content changes, computes a minimal
`ReconcilePlan`, dispatches each action to the first supporting executor, and
logs failures loudly without silently swallowing service errors.

## Development

```bash
ruff check .
mypy src
pytest
```

CI installs the Graphviz system package, then runs lint, type checking, and all
tests (including mock-based runtime tests that need no DDS stack).
