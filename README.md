# graph2ros

[![CI](https://github.com/jrvrc/graph2ros/actions/workflows/ci.yml/badge.svg)](https://github.com/jrvrc/graph2ros/actions/workflows/ci.yml)
[![PyPI version](https://img.shields.io/pypi/v/graph2ros)](https://pypi.org/project/graph2ros/)
[![Python versions](https://img.shields.io/pypi/pyversions/graph2ros)](https://pypi.org/project/graph2ros/)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

**Main repository:** [github.com/jrvrc/graph2ros](https://github.com/jrvrc/graph2ros)

`graph2ros` compiles a declarative **Graphviz DOT** description of a robot into
a validated **Graph IR** (`robot_manifest.json`), generates standard **ROS 2**
artifacts, and computes/applies **live reconcile plans** between two snapshots.

- **Static generation:** URDF/Xacro, `ros2_control` YAML, per-node parameter
  YAMLs, and a standard ROS 2 Python launch file.
- **Dynamic wiring:** typed `ReconcilePlan` diff plus an optional ROS 2
  reconciler node and executor adapters.
- **Natural-language authoring:** [`docs/robot_author_agent.md`](docs/robot_author_agent.md)
  guides AI coding agents from plain English to reference-accurate `robot.dot`
  files validated end-to-end.
- **License:** [Apache-2.0](LICENSE). See [NOTICE](NOTICE) and
  [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).
- **Pure-Python core:** the core compiler and tests require **no ROS 2
  installation**. ROS 2 imports live only in `graph2ros.ros` and are lazy.

<a href="docs/assets/demo.gif"><img src="docs/assets/demo.gif" width="900" alt="graph2ros live demo: validate, build, launch on ROS 2, list active controllers, publish TwistStamped and observe odometry motion"></a>

*Live ROS 2 Lyrical demo: validate with `--strict`, build the DiffBot artifacts,
launch mock hardware, verify active controllers, publish `TwistStamped`, and
observe odometry motion.*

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

Requires Python >= 3.11 and the external **Graphviz CLI** (`dot`, EPL-2.0 — install
it separately, for example `sudo apt-get install graphviz`; see
[External requirement: Graphviz CLI](#external-requirement-graphviz-cli)).

```bash
python -m pip install graph2ros
```

For contributors:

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
# Validate DOT against the built-in Device Catalog (--strict treats warnings as errors)
graph2ros validate examples/diff_drive/robot.dot
graph2ros validate examples/diff_drive/robot.dot --strict

# Validate with a user catalog deep-merged over the built-in catalog
graph2ros validate examples/diff_drive/robot.dot --catalog my_catalog.yaml

# Export the RobotGraphIR JSON Schema
graph2ros schema

# Build static artifacts into --out (emits robot.rviz alongside the other files)
graph2ros build examples/diff_drive/robot.dot --out build/diff_drive

# Scaffold a ready-to-colcon-build ament_cmake ROS 2 package
graph2ros build examples/ros2_control_diffbot/robot.dot --out /tmp/diffbot_bringup \
  --ros-pkg diffbot_bringup

# Add a Gazebo Sim ros_gz_bridge config (<out>/gz_bridge.yaml, or config/ under --ros-pkg)
graph2ros build examples/turtlebot3_waffle_pi/robot.dot \
  --catalog examples/turtlebot3_waffle_pi/catalog.yaml --out build/tb3 --gz-bridge

# Import an existing URDF or Xacro description into a graph2ros DOT file
graph2ros import-urdf robot.urdf --out robot.dot
graph2ros import-urdf robot.urdf.xacro --out robot.dot --name my_robot --rankdir TB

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
├── robot.launch.py          # standard ROS 2 Python launch with topic remappings
├── robot.rviz               # ready-to-open RViz2 config (auto Fixed Frame + displays)
└── gz_bridge.yaml           # optional, only with --gz-bridge
```

`robot.rviz` selects `map` when `slam_toolbox` / `map_server` / `amcl` is
present, `odom` for `ekf_node` / `diff_drive_controller`, and otherwise the
kinematic root link. It includes Grid, RobotModel (`/robot_description`), and TF
displays, and auto-wires deduplicated `LaserScan`, `Image`, `Map`, and
`Odometry` topic displays with the edge's resolved QoS reliability/durability.
No display is generated for `sensor_msgs/msg/Imu` because standard
`rviz_default_plugins` does not ship an IMU display plugin.

With `--ros-pkg <pkg_name>` (REP-144 validated), `graph2ros build` writes an
`ament_cmake` package scaffold instead: `package.xml`,
`CMakeLists.txt`, `urdf/`, `config/{robot_manifest.json,controllers.yaml,params/}`,
`launch/robot.launch.py` (using `FindPackageShare` / `PathJoinSubstitution` and
an optional `use_rviz:=true` arg), `rviz/robot.rviz`, and optional
`config/gz_bridge.yaml`.

`--gz-bridge` generates a modern `ros_gz_bridge` array-of-maps config
(Gazebo Harmonic+ `gz.msgs.*` types) with an always-present `/clock` bridge,
deduplicated sensor/odometry/command topics, optional edge/node `gz_topic` and
`gz_direction` overrides, and warnings for unmapped message types (for example
`TwistStamped` or `OccupancyGrid`).

`graph2ros import-urdf` parses URDF XML with the standard library (expanding
`*.xacro` via the external `xacro` CLI subprocess), preserves links, masses,
primitive geometry or `mesh="..."` attributes, joints/origins/axes/limits,
`<ros2_control>` interfaces and hardware plugin, and emits dashed kinematic
edges plus clustered body/actuator/sensor/frame subgraphs. Arm-like chains with
three or more revolute position-controlled joints default to `rankdir=TB`.

## Tested Open-Source Robots

Each example below is validated against an upstream open-source robot description (`xacro` expansion, kinematic/TF tree, and, where upstream provides them, `<ros2_control>` interfaces and controllers). Click any robot name for its DOT source, parity notes, and attribution. Click any graph preview (or the link below it) to open the full-size SVG.

| Robot | `graph2ros` Graph (DOT → SVG) |
| :--- | :---: |
| **[`ros2_control` DiffBot](examples/ros2_control_diffbot/README.md)**<br>2WD diff-drive • mock hardware • Apache-2.0<br><br><img src="docs/assets/ros2_control_diffbot_robot.png" width="260" alt="ros2_control DiffBot"><br><sub>Rendered from upstream URDF visual primitives</sub> | <a href="docs/assets/ros2_control_diffbot_graph.svg"><img src="docs/assets/ros2_control_diffbot_graph.svg" width="540" alt="DiffBot DOT graph"></a><br>[View full-size SVG](docs/assets/ros2_control_diffbot_graph.svg) |
| **[TurtleBot3 Waffle Pi](examples/turtlebot3_waffle_pi/README.md)**<br>Diff-drive • LiDAR + IMU + Camera • Apache-2.0<br><br><img src="docs/assets/turtlebot3_waffle_pi_robot.png" width="260" alt="TurtleBot3 Waffle Pi"><br><sub>Rendered from upstream visual STL meshes</sub> | <a href="docs/assets/turtlebot3_waffle_pi_graph.svg"><img src="docs/assets/turtlebot3_waffle_pi_graph.svg" width="540" alt="TurtleBot3 Waffle Pi DOT graph"></a><br>[View full-size SVG](docs/assets/turtlebot3_waffle_pi_graph.svg) |
| **[Universal Robots UR5e](examples/ur5e/README.md)**<br>6-DoF arm • revolute chain + limits • BSD-3-Clause<br><br><img src="docs/assets/ur5e_robot.png" width="260" alt="UR5e 6-DoF arm"><br><sub>Rendered from upstream visual Collada meshes</sub> | <a href="docs/assets/ur5e_graph.svg"><img src="docs/assets/ur5e_graph.svg" width="540" alt="UR5e DOT graph"></a><br>[View full-size SVG](docs/assets/ur5e_graph.svg) |
| **[Unitree G1 23-DoF](examples/unitree_g1/README.md)**<br>Humanoid • 23 revolute joints (legs, waist, arms) • BSD-3-Clause<br><br><img src="docs/assets/unitree_g1_robot.png" width="260" alt="Unitree G1 23-DoF humanoid"><br><sub>Rendered from upstream visual STL meshes</sub> | <a href="docs/assets/unitree_g1_graph.svg"><img src="docs/assets/unitree_g1_graph.svg" width="540" alt="Unitree G1 DOT graph"></a><br>[View full-size SVG](docs/assets/unitree_g1_graph.svg) |
| **[Unitree Go2](examples/unitree_go2/README.md)**<br>Quadruped • 12 revolute joints (4×3-DoF legs) • BSD-3-Clause<br><br><img src="docs/assets/unitree_go2_robot.png" width="260" alt="Unitree Go2 quadruped"><br><sub>Rendered from upstream visual Collada meshes</sub> | <a href="docs/assets/unitree_go2_graph.svg"><img src="docs/assets/unitree_go2_graph.svg" width="540" alt="Unitree Go2 DOT graph"></a><br>[View full-size SVG](docs/assets/unitree_go2_graph.svg) |
| **[AscTec Hummingbird](examples/asctec_hummingbird/README.md)**<br>Quadrotor • 4 continuous rotors + IMU • Apache-2.0<br><br><img src="docs/assets/asctec_hummingbird_robot.png" width="260" alt="AscTec Hummingbird quadrotor"><br><sub>Rendered from upstream visual Collada meshes</sub> | <a href="docs/assets/asctec_hummingbird_graph.svg"><img src="docs/assets/asctec_hummingbird_graph.svg" width="540" alt="AscTec Hummingbird DOT graph"></a><br>[View full-size SVG](docs/assets/asctec_hummingbird_graph.svg) |

The example robot PNGs were rendered locally with VTK from the expanded upstream
URDF **visual** geometry only — primitive visuals for DiffBot, visual STL meshes
for TurtleBot3 and Unitree G1, and visual Collada `.dae` meshes for UR5e,
Unitree Go2, and the AscTec Hummingbird (using embedded material colors for
UR5e and Go2, and upstream Gazebo Red/Blue rotor materials for the Hummingbird)
— using smooth normals, studio lighting, anti-aliasing, and a soft ground
shadow. No upstream URDFs, meshes, photos, or screenshots are vendored;
upstream collision geometry is not rendered. See
[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for upstream repository
attribution, pinned commits, and licenses. The documentation graph SVGs use an
explicit white background and dark text so they remain readable on GitHub light
and dark themes.

## Generate Robots from Natural Language

Point your AI coding agent at [`docs/robot_author_agent.md`](docs/robot_author_agent.md)
with a plain-English description to produce a validated `robot.dot` (and
optional `catalog.yaml`) along with verified ROS 2 artifacts
(`robot.urdf.xacro`, `controllers.yaml`, `params/*.yaml`, `robot.launch.py`,
`robot.svg`).

Quick template:

> Follow `docs/robot_author_agent.md`. Design `examples/<name>/robot.dot` for a `<drive type / arm>` robot with `<sensors>`, `<controllers>`, and `<SLAM or localization>` on ROS 2 `<distro>`.

### Existing Open-Source Robots

- **Clearpath Husky A200 (Outdoor 4WD + 3D LiDAR + EKF + Mapping):**
  > Follow `docs/robot_author_agent.md`. Create `examples/husky_a200/robot.dot` for a Clearpath Husky A200 (skid-steer/diff-drive via `diff_drive_controller`) with a front 3D LiDAR on the top plate, an IMU inside the chassis, `robot_localization` EKF odometry, and `slam_toolbox` mapping on ROS 2 Jazzy. Use `TwistStamped` for `cmd_vel` and make sure only one node owns `odom -> base_link`.

- **Linorobot2 Mecanum (Holonomic + Localization Mode):**
  > Follow `docs/robot_author_agent.md`. Create `examples/linorobot2_mecanum/robot.dot` matching Linorobot2's mecanum configuration with four driven wheels, a 2D LiDAR, an IMU, a front RGB camera, and Nav2 localization mode (`map_server` + `amcl` + `nav2_controller`, no `slam_toolbox`). Verify all joint names and controller interfaces.

- **Franka Research 3 / Panda (7-DoF Manipulator):**
  > Follow `docs/robot_author_agent.md`. Create `examples/franka_fr3/robot.dot` (with a local `catalog.yaml` if needed) for a 7-DoF Franka arm using `revolute` joints with reference joint limits, `joint_trajectory_controller` (`position` command / `position, velocity` state interfaces), and a `world -> ... -> hand/tcp` kinematic chain laid out top-to-bottom (`rankdir=TB`).

- **Husarion ROSbot XL (Namespaced Mobile Robot):**
  > Follow `docs/robot_author_agent.md`. Create `examples/rosbot_xl/robot.dot` for a Husarion ROSbot XL with its 4 wheels, LiDAR, IMU, and RGB camera. Model the compute nodes cleanly with explicit frame IDs and QoS profiles, and verify the generated `xacro` and `controllers.yaml`.

- **F1TENTH Race Car (Ackermann Steering):**
  > Follow `docs/robot_author_agent.md`. Create `examples/f1tenth/robot.dot` (with a local `catalog.yaml` for steering/drive joints) modeling a 1/10-scale Ackermann race car with a front 2D LiDAR, IMU, Ackermann steering controller, and teleop input. Document any controller assumptions.

### Custom / Non-Existing Concept Robots

- **SproutBot — Greenhouse Inspection Rover:**
  > Follow `docs/robot_author_agent.md`. Design `examples/sproutbot/robot.dot` for a fictional compact greenhouse rover: diff-drive base (`ros2_control` mock hardware, 0.45 m track width, 0.08 m wheel radius), **front and rear 2D LiDARs** (`rate="15"`), a chassis IMU, a front RGB plant-inspection camera, EKF odometry, and `slam_toolbox` mapping. Explicitly list any estimated masses or offsets.

- **ShelfReach — Warehouse Mobile Manipulator:**
  > Follow `docs/robot_author_agent.md`. Design `examples/shelf_reach/robot.dot` for a fictional mobile manipulator combining a heavy diff-drive mobile base (`wheel_separation="0.55"`, `wheel_radius="0.10"`) with a vertical prismatic lift mount and a 6-DoF revolute arm ending in `tool0`, plus a wrist-mounted RGB camera and base LiDAR. Use separate controllers for the base and the arm, and include dashed kinematic edges showing the full TF tree.

- **QuietCart — Library Book-Return Robot:**
  > Follow `docs/robot_author_agent.md`. Design `examples/quiet_cart/robot.dot` for an indoor autonomous book cart using a differential-drive base, a front LiDAR, an IMU, a front RGB camera connected to an image rectification node (`managed="true"`), and localization-only navigation (`map_server` + `amcl` + `nav2_controller`) on a pre-built map.

- **HelioSweep — Solar-Panel Cleaning Rover:**
  > Follow `docs/robot_author_agent.md`. Design `examples/helio_sweep/robot.dot` for a fictional 4-wheel solar-panel cleaning rover with a tilting brush boom (`revolute` joint with ±45° limits), front RGB camera, and chassis IMU. Keep the drive wheels and brush actuator under `ros2_control` mock hardware and render the SVG cleanly.

- **AbyssMini — Concept Underwater ROV (Non-Ground Example):**
  > Follow `docs/robot_author_agent.md`. Create `examples/abyss_mini/robot.dot` and a minimal `examples/abyss_mini/catalog.yaml` for a small fictional inspection ROV with 4 horizontal/vertical thruster actuators, a waterproof front RGB camera, an IMU, and a depth sensor topic publishing `sensor_msgs/msg/FluidPressure`. Verify `graph2ros validate`, `build`, `render`, and `xacro`.

### Iterative Edit & Rewiring Prompts (`graph2ros diff`)

- **Add a Sensor & Rewire Live:**
  > Follow `docs/robot_author_agent.md`. Copy `examples/diff_drive/robot.dot` to `/tmp/diff_drive_v2.dot`, change `lidar_front` to `20 Hz`, add a rear-facing `lidar_rear` at `xyz="-0.16,0.0,0.12"`, rewire `slam` to consume `lidar_rear`, and run `graph2ros diff` against the original manifest to inspect the reconcile plan.

- **Switch Mapping → Localization Safely:**
  > Follow `docs/robot_author_agent.md`. Create a localization variant of `examples/turtlebot3_waffle_pi/robot.dot` by replacing `slam_toolbox` with `map_server -> amcl` (no simultaneous `map -> odom` broadcasters). Run `validate`, `build`, and `diff` against the mapping manifest and explain every action in the plan.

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
    teleop [kind="ros_node", pkg="teleop_twist_keyboard", exec="teleop_twist_keyboard", interactive="true"];
    diff_drive_ctrl [
      kind="ros_node",
      pkg="controller_manager",
      exec="spawner",
      controller_type="diff_drive_controller/DiffDriveController",
      wheel_separation="0.33",
      wheel_radius="0.05",
      use_stamped_vel="true"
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
- `ComponentContainerExecutor` (`composition_interfaces` LoadNode/UnloadNode;
  defaults to the standard `/ComponentManager` container node name)
- `ControllerManagerExecutor` (`controller_manager_msgs`; loads, configures, and
  activates controllers, and applies changed parameters live before reactivating)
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
`ReconcilePlan`, runs service calls off the ROS executor callback thread so
`rclpy` does not report "Executor is already spinning", dispatches each action
to the first supporting executor, and logs failures loudly without silently
swallowing service errors.

Interactive DOT nodes (`interactive="true"`, such as
`teleop_twist_keyboard`) are launched only when stdin is a TTY. Pass
`enable_interactive_nodes:=true` to force them in headless launches.

## Development

```bash
ruff check .
mypy src
pytest
```

CI installs the Graphviz system package, then runs lint, type checking, and all
tests (including mock-based runtime tests that need no DDS stack).
