# Unitree Go2 quadruped

Four-legged quadruped robot with 12 revolute leg joints (4 × 3-DoF hip/thigh/calf
chains), fixed head shells and rotor/calf frames, and fixed IMU, radar, and front
camera frames.

| Upstream robot (locally rendered) | `graph2ros` DOT graph |
| :---: | :---: |
| <a href="../../docs/assets/unitree_go2_robot.png"><img src="../../docs/assets/unitree_go2_robot.png" width="280" alt="Unitree Go2 quadruped rendered from upstream visual Collada meshes"></a> | <a href="../../docs/assets/unitree_go2_graph.svg"><img src="../../docs/assets/unitree_go2_graph.svg" width="540" alt="Unitree Go2 quadruped DOT graph"></a><br>[View full-size SVG](../../docs/assets/unitree_go2_graph.svg) |

## Upstream source

- **Repository:** <https://github.com/unitreerobotics/unitree_ros>
- **Branch / commit:** `master` @ `743b282fe037feace1e4a4b7e3439fbbdb16c4b6`
- **Target:** `robots/go2_description/urdf/go2_description.urdf`
- **License:** BSD-3-Clause (permissive and compatible with `graph2ros`'s
  Apache-2.0 license; no upstream code, URDF, or mesh is vendored)
- **Robot image:** `docs/assets/unitree_go2_robot.png` was rendered locally with
  VTK from the expanded upstream URDF's `<visual>` Collada `.dae` meshes only
  (`dae/base.dae`, `dae/hip.dae`, `dae/thigh.dae`, `dae/thigh_mirror.dae`,
  `dae/calf.dae`, `dae/calf_mirror.dae`, `dae/foot.dae`) with their embedded
  material colors at zero joint angles, honoring each DAE node matrix and the
  upstream visual origin rotations, using smooth normals, studio lighting,
  anti-aliasing, and a soft ground shadow. Collision meshes/boxes are not used.
  No upstream photo, screenshot, URDF, or mesh is vendored.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (`go2_description.urdf`) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | 42 links: `base`, `Head_upper`, `Head_lower`, `imu`, `radar`, `front_camera`, plus 9 links per leg (`{FL,FR,RL,RR}_{hip,hip_rotor,thigh,thigh_rotor,calf,calflower,calflower1,calf_rotor,foot}`) | Same 42 link names and TF frames | Exact |
| Joints / TF tree | 41 joints: 12 `revolute` joints (4 hips on X, 4 thighs and 4 calves on Y) and 29 `fixed` joints (head shells, 12 leg rotors, 8 calf frames, feet, IMU, radar, front camera) | Same 41 joint names, types, parent/child links, origins, RPY, axes, and limits | Exact |
| Joint limits | Hips `-1.0472..1.0472` rad, effort 23.7 Nm, 30.1 rad/s; FL/FR thighs `-1.5708..3.4907`, RL/RR thighs `-0.5236..4.5379`, effort 23.7 Nm, 30.1 rad/s; calves `-2.7227..-0.83776`, effort 45.43 Nm, 15.70 rad/s | Same per-joint lower/upper/effort/velocity values | Exact |
| Link masses | Exact upstream masses for the 33 links with `<inertial>` (`base` 6.921 kg, `Head_upper`/`Head_lower` 0.001 kg each, hips 0.678 kg, thighs 1.152 kg, calves 0.154 kg, feet 0.04 kg, rotor links 0.089 kg, `imu`/`radar` 0 kg); 9 links (`*_calflower`, `*_calflower1`, `front_camera`) have no `<inertial>` | Same masses; the 9 links without `<inertial>` stay inertial-free geometry frames | Exact |
| Visual/collision geometry | Visual DAE meshes on `base` and each leg's hip/thigh/calf/foot (17 links); upstream collision meshes/boxes and collision origins on articulated links; no `<visual>` on 25 fixed frame/rotor/head-shell links | Primitive boxes sized from upstream visual DAE mesh bounds in the link frame; `geometry="none"` for all 25 links with no upstream `<visual>` | Matched with primitive approximations |
| `<ros2_control>` | None — `unitree_ros` is a URDF/MJCF description package; Unitree low-level control is exposed through the separate SDK/DDS interface | One `mock_components/GenericSystem` block per 12 revolute joints exposing `position` command and `position`, `velocity` state interfaces | Added for static ROS 2 generation |
| Controller | No controller configuration in upstream description | Generated `go2_controller` (`joint_trajectory_controller/JointTrajectoryController`) controlling all 12 joints in upstream kinematic order, plus `joint_state_broadcaster`; DOT edges from `go2_controller` target `port="position"` | Matched to standard JTC interface set |
| Sensors / frames | Fixed `imu`, `radar`, and `front_camera` frames only (no ROS 2 drivers or topic contracts) | Same fixed frames with exact transforms; no sensor driver nodes, topics, or QoS edges are invented | Matched |
| Runtime smoke test | — | Static: `xacro`, `check_urdf`, `py_compile`, `ros2 launch --show-args`, and diff no-op verified | Static only |

### Intentional simplifications

- Visual and collision meshes are replaced by primitive boxes sized from each
  upstream visual DAE mesh's link-frame bounding box (after the DAE node
  transform): `base` 0.460 × 0.194 × 0.186 m, hip 0.118 × 0.076 × 0.099 m,
  thigh 0.097 × 0.073 × 0.278 m, calf 0.058 × 0.040 × 0.267 m, and foot
  0.045 × 0.040 × 0.039 m. `thigh_mirror.dae` and `calf_mirror.dae` share the
  same extents. Upstream `<visual>`/`<collision>` origin offsets and rotations
  (for example the π rotations on `FR_hip`, `RL_hip`, and `RR_hip` visuals and
  the collision origins), inertial centers of mass, and upstream inertia
  tensors are not modeled; `graph2ros` uses link-origin isotropic inertia
  approximations. Upstream fixed-joint `dont_collapse="true"` attributes are
  not emitted by the generator.
- Upstream `go2_description.urdf` defines no `<ros2_control>` blocks or ROS 2
  controller configuration. The `go2_joint` catalog kind adds mock hardware
  with position command and position + velocity state interfaces so
  `graph2ros build` can produce a runnable controller-manager launch scaffold;
  it is not a claim about the real Go2 low-level control stack.
- The fixed `imu`, `radar`, and `front_camera` links are preserved exactly, but
  upstream provides no ROS 2 drivers or topic names for them, so no sensor DDS
  wiring is drawn.
- Dashed `kind="kinematic"` edges visualize the 41-joint quadruped TF tree
  without creating DDS remappings or reconcile actions.

## Reproduce

```bash
graph2ros validate examples/unitree_go2/robot.dot --catalog examples/unitree_go2/catalog.yaml
graph2ros build examples/unitree_go2/robot.dot --catalog examples/unitree_go2/catalog.yaml --out /tmp/build_unitree_go2
graph2ros render examples/unitree_go2/robot.dot --out docs/assets/unitree_go2_graph.svg

xacro /tmp/build_unitree_go2/robot.urdf.xacro > /tmp/generated_unitree_go2.urdf
check_urdf /tmp/generated_unitree_go2.urdf
python -m py_compile /tmp/build_unitree_go2/robot.launch.py
graph2ros diff /tmp/build_unitree_go2/robot_manifest.json examples/unitree_go2/robot.dot --catalog examples/unitree_go2/catalog.yaml
```
