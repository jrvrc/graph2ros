# AscTec Hummingbird quadrotor

Quadrotor UAV with a fixed floating-base body frame, four vertical continuous
rotor joints, and an ADIS16448 IMU frame.

| Upstream robot (locally rendered) | `graph2ros` DOT graph |
| :---: | :---: |
| <a href="../../docs/assets/asctec_hummingbird_robot.png"><img src="../../docs/assets/asctec_hummingbird_robot.png" width="280" alt="AscTec Hummingbird quadrotor rendered from upstream visual Collada meshes"></a> | <a href="../../docs/assets/asctec_hummingbird_graph.svg"><img src="../../docs/assets/asctec_hummingbird_graph.svg" width="540" alt="AscTec Hummingbird quadrotor DOT graph"></a><br>[View full-size SVG](../../docs/assets/asctec_hummingbird_graph.svg) |

## Upstream source

- **Repository:** <https://github.com/ethz-asl/rotors_simulator>
- **Branch / commit:** `master` @ `cd813b7a8c375d677352aa20ad20047feb661126`
- **Target:** `rotors_description/urdf/hummingbird_base.xacro` (which includes
  `hummingbird.xacro`, `multirotor_base.xacro`, and `component_snippets.xacro`;
  expanded with `namespace:=hummingbird`)
- **License:** Apache-2.0 (`rotors_description/package.xml` declares
  `<license>ASL 2.0</license>` and the xacro file headers are Apache License
  2.0; permissive and compatible with `graph2ros`'s Apache-2.0 license; no
  upstream code, xacro, or mesh is vendored)
- **Robot image:** `docs/assets/asctec_hummingbird_robot.png` was rendered
  locally with VTK from the expanded upstream URDF's `<visual>` Collada `.dae`
  meshes only (`meshes/hummingbird.dae`, `meshes/propeller_cw.dae`,
  `meshes/propeller_ccw.dae` at the upstream 0.1 scale), using neutral gray
  shading for the body mesh (the DAE files carry no embedded materials),
  upstream Gazebo `Red`/`Blue` material overrides for the rotors (`rotor_0`
  red; `rotor_1`, `rotor_2`, and `rotor_3` blue), smooth normals, studio
  lighting, anti-aliasing, and a soft ground shadow. Collision geometry is not
  used. No upstream photo, screenshot, xacro, URDF, or mesh is vendored.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (expanded `hummingbird_base.xacro`) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | 7 links: `hummingbird/base_link` (floating-base root frame, no inertial or visual), `hummingbird/base_link_inertia` (body), `hummingbird/rotor_0`..`hummingbird/rotor_3`, and `hummingbird/imu_link` | Same 7 namespace-prefixed link names and TF frames | Exact |
| Joints / TF tree | 6 joints: fixed `hummingbird/base_joint`; four `continuous` rotor joints (`hummingbird/rotor_0_joint`..`hummingbird/rotor_3_joint`) with axis Z and origins `(0.17, 0, 0.01)`, `(0, 0.17, 0.01)`, `(-0.17, 0, 0.01)`, `(0, -0.17, 0.01)`; `revolute` `hummingbird/imu_joint` at identity with zero limits | Same joint names, types, parents/children, origins, axes, and limits; `imu_joint` axis is emitted explicitly as `1 0 0` (the URDF default) | Exact |
| Link masses | `base_link_inertia` 0.68 kg, each rotor 0.009 kg, `imu_link` 0.015 kg; `base_link` has no `<inertial>` | Same masses; `base_link` remains an inertial-free root frame | Exact |
| Rotor directions | `rotor_0` CW (front), `rotor_1` CCW (left), `rotor_2` CW (back), `rotor_3` CCW (right), from upstream `hummingbird.xacro` and motor plugin metadata | Represented in DOT labels and compatible `propeller_cw.dae`/`propeller_ccw.dae` visuals; Gazebo motor plugins are not emitted | Matched in description/labels |
| Rotor limits | Upstream `<limit effort="2000" velocity="${max_rot_velocity}" />` is commented out; the expanded URDF has no active rotor `<limit>` (`max_rot_velocity` property is 838 rad/s) | Generated continuous joints carry `graph2ros`'s fallback `<limit effort="100.0" velocity="20.0"/>` | Documented fallback |
| Visual/collision geometry | Body visual `hummingbird.dae`; rotor visuals `propeller_{cw,ccw}.dae` at scale 0.1; body collision box 0.1 × 0.1 × 0.12 m; rotor collision cylinders radius 0.1 m, length 0.005 m | Body primitive box 0.462 × 0.460 × 0.086 m sized from the visual DAE bounds; rotor primitive cylinders radius 0.1 m, length 0.005 m matching the upstream rotor collision | Matched with primitive approximations |
| `<ros2_control>` | None — upstream provides Gazebo plugins only | Four `mock_components/GenericSystem` blocks exposing `velocity` command and `position`, `velocity` state interfaces | Added for static ROS 2 generation |
| Controller | None — upstream uses Gazebo motor model and controller interface plugins | Generated `hummingbird_controller` (`forward_command_controller/ForwardCommandController`) with all 4 rotor joints and `interface_name: velocity`, plus `joint_state_broadcaster`; DOT edges from `hummingbird_controller` target `port="velocity"` | Added mock-hardware controller |
| Sensors / frames | `hummingbird/imu_link` with upstream Gazebo IMU plugin; no ROS 2 driver or topic contract | IMU link, joint, and transform preserved exactly; no ROS 2 sensor driver, topic, or QoS edges are invented; Gazebo plugins are omitted | Matched |
| Runtime smoke test | — | Static: `xacro`, `check_urdf`, `py_compile`, `ros2 launch --show-args`, and diff no-op verified | Static only |

### Intentional simplifications

- The body visual mesh is replaced by a primitive box sized from
  `hummingbird.dae` bounds (0.462 × 0.460 × 0.086 m) for both visual and
  collision, rather than the upstream 0.1 × 0.1 × 0.12 m collision box. Rotor
  visuals/collisions use the upstream collision cylinder (radius 0.1 m, length
  0.005 m). Inertia tensors use `graph2ros` isotropic approximations rather
  than the upstream body/rotor/IMU inertia matrices, and the DAE visual origin
  offsets are not modeled (upstream link inertial/visual origins are identity).
- The expanded upstream URDF has no active `<limit>` on the continuous rotor
  joints; the intended upstream limit is commented out. `graph2ros` emits its
  standard fallback `<limit effort="100.0" velocity="20.0"/>` on continuous
  joints. These fallback values are not upstream limits, and the mock
  `forward_command_controller` commands velocity only.
- Upstream `hummingbird/imu_joint` is a `revolute` joint with zero effort,
  lower, upper, and velocity limits (effectively locked). That upstream joint
  type and its zero limits are preserved instead of being rewritten to `fixed`.
- Upstream provides no `<ros2_control>` blocks or ROS 2 controller config; it
  uses Gazebo motor model and controller interface plugins. The four
  mock-hardware velocity interface blocks and `ForwardCommandController`
  wiring are a `graph2ros` addition for runnable ROS 2 artifacts, not a claim
  about the upstream Gazebo stack.
- The IMU frame is preserved exactly, but no ROS 2 sensor driver or topic
  wiring is drawn because upstream only provides Gazebo plugin parameters.
- Dashed `kind="kinematic"` edges visualize the 6-joint TF tree without
  creating DDS remappings or reconcile actions.

## Reproduce

```bash
graph2ros validate examples/asctec_hummingbird/robot.dot --catalog examples/asctec_hummingbird/catalog.yaml
graph2ros build examples/asctec_hummingbird/robot.dot --catalog examples/asctec_hummingbird/catalog.yaml --out /tmp/build_asctec_hummingbird
graph2ros render examples/asctec_hummingbird/robot.dot --out docs/assets/asctec_hummingbird_graph.svg

xacro /tmp/build_asctec_hummingbird/robot.urdf.xacro > /tmp/generated_asctec_hummingbird.urdf
check_urdf /tmp/generated_asctec_hummingbird.urdf
python -m py_compile /tmp/build_asctec_hummingbird/robot.launch.py
graph2ros diff /tmp/build_asctec_hummingbird/robot_manifest.json examples/asctec_hummingbird/robot.dot --catalog examples/asctec_hummingbird/catalog.yaml
```
