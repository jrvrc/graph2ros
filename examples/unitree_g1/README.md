# Unitree G1 (23-DoF)

Humanoid robot with 12 leg joints, a waist-yaw torso joint, 10 arm joints, and
fixed head, logo, IMU, RealSense D435, and Livox MID-360 frame links.

| Upstream robot (locally rendered) | `graph2ros` DOT graph |
| :---: | :---: |
| <a href="../../docs/assets/unitree_g1_robot.png"><img src="../../docs/assets/unitree_g1_robot.png" width="280" alt="Unitree G1 23-DoF humanoid rendered from upstream visual STL meshes"></a> | <a href="../../docs/assets/unitree_g1_graph.svg"><img src="../../docs/assets/unitree_g1_graph.svg" width="540" alt="Unitree G1 23-DoF DOT graph"></a><br>[View full-size SVG](../../docs/assets/unitree_g1_graph.svg) |

## Upstream source

- **Repository:** <https://github.com/unitreerobotics/unitree_ros>
- **Branch / commit:** `master` @ `743b282fe037feace1e4a4b7e3439fbbdb16c4b6`
- **Target:** `robots/g1_description/g1_23dof_mode_10.urdf` (upstream
  `mode_machine` 10, the current 23-DoF G1 description; the older `g1_23dof.urdf`
  is marked deprecated in the upstream README)
- **License:** BSD-3-Clause (permissive and compatible with `graph2ros`'s
  Apache-2.0 license; no upstream code, URDF, or mesh is vendored)
- **Robot image:** `docs/assets/unitree_g1_robot.png` was rendered locally with
  VTK from the expanded upstream URDF's `<visual>` STL meshes only
  (`meshes/*.STL`) with upstream `dark` (`rgba="0.2 0.2 0.2 1"`) and `white`
  (`rgba="0.7 0.7 0.7 1"`) material colors at zero joint angles, using smooth
  normals, studio lighting, anti-aliasing, and a soft ground shadow. Collected
  `<collision>` meshes and boxes are not used. No upstream photo or screenshot
  is vendored.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (`g1_23dof_mode_10.urdf`) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | 30 links: `pelvis`, `torso_link`, `logo_link`, `head_link`, `imu_in_torso`, `imu_in_pelvis`, `d435_link`, `mid360_link`, 12 left/right leg links, and 10 left/right arm links | Same 30 link names and TF frames | Exact |
| Joints / TF tree | 29 joints: 23 `revolute` joints (6 left leg, 6 right leg, 1 waist, 5 left arm, 5 right arm) and 6 `fixed` frame joints | Same 29 joint names, types, parents/children, origins, RPY, and axes | Exact |
| Joint limits | Leg/waist/arm lower/upper limits, efforts (25–139 Nm), and velocities (20–37 rad/s) from upstream | Same lower/upper/effort/velocity values per joint | Exact |
| Link masses | Exact upstream masses for all 26 links with `<inertial>` (pelvis 3.813 kg, torso 6.78 kg, head 1.036 kg, etc.) | Same masses; the four sensor/IMU frame links have no `<inertial>` and are emitted as geometry-free frames | Exact |
| Visual/collision geometry | Upstream visual/collision STL meshes with per-link origins | Primitive boxes sized from upstream visual STL mesh bounds; no meshes are embedded | Matched with primitive approximations |
| `<ros2_control>` | None — upstream `unitree_ros` is a URDF/MJCF description package; Unitree low-level control is exposed through the separate SDK/DDS interface | One `mock_components/GenericSystem` block per actuated joint exposing `position` command and `position`, `velocity` state interfaces | Added for static ROS 2 generation |
| Controller | No controller configuration in upstream description | Generated `g1_controller` (`joint_trajectory_controller/JointTrajectoryController`) controlling all 23 joints in kinematic order, plus `joint_state_broadcaster`; DOT edges from `g1_controller` target `port="position"` | Matched to standard JTC interface set |
| Sensors / frames | Fixed `d435_link` camera, `mid360_link` LiDAR, `imu_in_torso`, and `imu_in_pelvis` frames only (no ROS 2 drivers or topic contracts) | Same fixed frames with exact transforms; no sensor driver nodes, topics, or QoS edges are invented | Matched |
| Runtime smoke test | — | Static: `xacro`, `check_urdf`, `py_compile`, `ros2 launch --show-args`, and dry-run reconciler verified | Static only |

### Intentional simplifications

- Mesh visuals/collisions are replaced by primitive boxes sized from each
  upstream visual STL mesh's bounding box, and empty sensor/IMU frames use
  `geometry="none"`. Inertia tensors use `graph2ros` isotropic approximations
  rather than the upstream inertial tensors, and per-link visual origin offsets
  are not modeled by the primitive generator.
- Upstream `g1_23dof_mode_10.urdf` defines no `<ros2_control>` or controller
  configuration. The `g1_joint` catalog kind adds mock hardware with position
  command and position + velocity state interfaces so `graph2ros build` can
  produce a runnable controller-manager launch scaffold; it is not a claim about
  the real G1 low-level control stack.
- The fixed `d435_link` (RealSense D435), `mid360_link` (Livox MID-360), and
  IMU frames are preserved exactly, but upstream provides no ROS 2 drivers or
  topic names for them, so no sensor DDS wiring is drawn.
- Dashed `kind="kinematic"` edges visualize the 29-joint humanoid TF tree
  without creating DDS remappings or reconcile actions.

## Reproduce

```bash
graph2ros validate examples/unitree_g1/robot.dot --catalog examples/unitree_g1/catalog.yaml
graph2ros build examples/unitree_g1/robot.dot --catalog examples/unitree_g1/catalog.yaml --out /tmp/build_unitree_g1
graph2ros render examples/unitree_g1/robot.dot --out docs/assets/unitree_g1_graph.svg

xacro /tmp/build_unitree_g1/robot.urdf.xacro > /tmp/generated_unitree_g1.urdf
check_urdf /tmp/generated_unitree_g1.urdf
python -m py_compile /tmp/build_unitree_g1/robot.launch.py
graph2ros diff /tmp/build_unitree_g1/robot_manifest.json examples/unitree_g1/robot.dot --catalog examples/unitree_g1/catalog.yaml
```
