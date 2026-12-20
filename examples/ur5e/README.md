# Universal Robots UR5e

6-DoF serial manipulator with revolute joints, per-joint position/velocity/
effort interfaces, and a `joint_trajectory_controller` (no diff-drive
assumptions).

| Upstream robot (locally rendered) | `graph2ros` DOT graph |
| :---: | :---: |
| <a href="../../docs/assets/ur5e_robot.png"><img src="../../docs/assets/ur5e_robot.png" width="280" alt="Universal Robots UR5e rendered from upstream visual Collada meshes"></a> | <a href="../../docs/assets/ur5e_graph.svg"><img src="../../docs/assets/ur5e_graph.svg" width="540" alt="UR5e DOT graph"></a><br>[View full-size SVG](../../docs/assets/ur5e_graph.svg) |

## Upstream source

- **Repository:** <https://github.com/UniversalRobots/Universal_Robots_ROS2_Description>
- **Branch / commit:** `jazzy` @ `8ea2f545ee723b8dbbe9f0509078400228a3e425`
- **Target:** `urdf/ur_mocked.urdf.xacro` with `ur_type:=ur5e name:=ur5e` and
  `config/ur5e/*.yaml`
- **License:** BSD-3-Clause (the `ur5e` meshes are covered by the repository
  BSD-3-Clause license; no separately licensed UR20/UR30 graphical-documentation
  meshes are used)
- **Robot image:** `docs/assets/ur5e_robot.png` was rendered locally with VTK
  from the expanded upstream URDF's `<visual>` Collada meshes
  (`meshes/ur5e/visual/*.dae`) including their embedded `JointGrey`, `Black`,
  `LinkGrey`, and `URBlue` material colors, at the upright showcase pose
  `shoulder_pan=0`, `shoulder_lift=-1.57`, `elbow=1.57`, `wrist_1=-1.57`,
  `wrist_2=-1.57`, `wrist_3=0` rad. Collision STL meshes are not used. No
  upstream photo or screenshot is vendored.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (`ur_mocked.urdf.xacro` + `config/ur5e`) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | 13 links: `world`, `base_link`, `base_link_inertia`, `shoulder_link`, `upper_arm_link`, `forearm_link`, `wrist_1_link`, `wrist_2_link`, `wrist_3_link`, `ft_frame`, `base`, `flange`, `tool0` | Same 13 link names and TF frames | Exact |
| Joints / TF tree | 12 joints: `base_joint`, `base_link-base_link_inertia`, 6 revolute arm joints (`shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint`), and fixed tool/base frames (`wrist_3_link-ft_frame`, `base_link-base_fixed_joint`, `wrist_3-flange`, `flange-tool0`) | Same 12 joint names, types, parent/child links, origins, RPY, and Z axes | Exact |
| Joint limits | `shoulder_pan`/`shoulder_lift`/`wrist_*`: ±2π rad, effort 150/28 Nm, velocity π rad/s; `elbow`: ±π rad, effort 150 Nm, velocity π rad/s; damping/friction 0 | Same lower/upper/effort/velocity and damping/friction values | Exact |
| Link masses | Base 4.0, shoulder 3.761, upper arm 8.058, forearm 2.846, wrist_1 1.37, wrist_2 1.3, wrist_3 0.365 kg | Same masses | Exact |
| `<ros2_control>` | Single `ur5e` system using `mock_components/GenericSystem`; 6 joints with command `position`, `velocity`, `effort` and state `position`, `velocity`, `effort`; two mock sensors (`tcp_fts_sensor`, `tcp_pose`) | Same plugin, split into one `<ros2_control>` block per actuator, exposing `position` command and `position`, `velocity` state interfaces to match the controller; sensor state interfaces and unclaimed effort/velocity command interfaces omitted | Matched to JTC interface set; grouping/sensors simplified |
| Controller | Upstream description provides mock hardware but no controller config | Generated `joint_trajectory_controller/JointTrajectoryController` (`arm_controller`) with joints inferred in kinematic order (`shoulder_pan_joint` → `wrist_3_joint`), `command_interfaces: [position]`, and `state_interfaces: [position, velocity]`, plus `joint_state_broadcaster`; DOT edges target `port="position"` | Matched with standard JTC subset of UR interfaces |
| Runtime smoke test | — | Generated launch started under ROS 2 Lyrical: `arm_controller` and `joint_state_broadcaster` both `active`; all 6 joints expose `position` command and `position`/`velocity` state interfaces claimed by JTC | Pass |

### Intentional simplifications

- Mesh visuals/collisions are replaced by primitive cylinders and empty frame
  links preserving exact TF transforms and masses; inertia tensors use
  `graph2ros`' isotropic approximations rather than the upstream tensors.
- `ur5e` upstream has one system-level `<ros2_control>` block; `graph2ros`
  emits one mock-hardware component per actuator, which the controller manager
  loads successfully.
- Upstream `ros2_control` sensor blocks (`tcp_fts_sensor`, `tcp_pose`) and
  per-state `initial_value` parameters are not modeled in the DOT example.
- The example catalog exposes the standard JTC interface set (`position`
  command; `position` + `velocity` state) per joint so the label, catalog,
  edges, URDF `<ros2_control>`, and `controllers.yaml` agree 100%. The
  upstream URDF also exposes velocity/effort command interfaces and an effort
  state interface, which are intentionally omitted here. Explicit
  `command_interfaces` / `state_interfaces` parameters can override the
  inferred controller subset when the catalog exposes more interfaces.
- Dashed `kind="kinematic"` edges visualize the 6-DoF serial TF chain in the
  rendered graph without creating DDS remappings or reconcile actions.

## Reproduce

```bash
graph2ros validate examples/ur5e/robot.dot --catalog examples/ur5e/catalog.yaml
graph2ros build examples/ur5e/robot.dot --catalog examples/ur5e/catalog.yaml --out /tmp/build_ur5e
graph2ros render examples/ur5e/robot.dot --out docs/assets/ur5e_graph.svg

xacro /tmp/build_ur5e/robot.urdf.xacro > /tmp/generated_ur5e.urdf
check_urdf /tmp/generated_ur5e.urdf
python -m py_compile /tmp/build_ur5e/robot.launch.py
graph2ros diff /tmp/build_ur5e/robot_manifest.json examples/ur5e/robot.dot --catalog examples/ur5e/catalog.yaml
```
