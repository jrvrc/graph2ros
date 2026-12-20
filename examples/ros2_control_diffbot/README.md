# `ros2_control` DiffBot (`example_2`)

Minimal two-wheel differential-drive mobile base with mock hardware,
`joint_state_broadcaster`, and `diff_drive_controller`.

| Upstream robot (locally rendered) | `graph2ros` DOT graph |
| :---: | :---: |
| <a href="../../docs/assets/ros2_control_diffbot_robot.png"><img src="../../docs/assets/ros2_control_diffbot_robot.png" width="280" alt="ros2_control DiffBot rendered from upstream URDF visual primitives"></a> | <a href="../../docs/assets/ros2_control_diffbot_graph.svg"><img src="../../docs/assets/ros2_control_diffbot_graph.svg" width="540" alt="DiffBot DOT graph"></a><br>[View full-size SVG](../../docs/assets/ros2_control_diffbot_graph.svg) |

## Upstream source

- **Repository:** <https://github.com/ros-controls/ros2_control_demos>
- **Branch / commit:** `jazzy` @ `a4089b736c756065703333389818d1dba20c555e`
- **Target:** `example_2` (`ros2_control_demo_example_2` and
  `ros2_control_demo_description/diffbot`)
- **License:** Apache-2.0
- **Robot image:** `docs/assets/ros2_control_diffbot_robot.png` was rendered
  locally with VTK from the expanded upstream `diffbot.urdf.xacro`
  (`use_mock_hardware:=true`) `<visual>` primitives only (orange box, black
  cylinder wheels, white sphere casters; `<collision>` geometry not used).
  Upstream `example_2/doc/diffbot.png` is a dark RViz screenshot, so it was not
  reused. No upstream screenshot or binary asset is vendored in this repository.

### REP-103 wheel coordinate note

The pinned upstream `ros2_control_demo_description/diffbot/urdf/diffbot_description.urdf.xacro`
places `left_wheel_joint` at `y = -base_width/2 = -0.05` and
`right_wheel_joint` at `y = +base_width/2 = +0.05`. That is opposite ROS
REP-103 (`+Y` is left). This example matches upstream faithfully so generated
TF trees and controller geometry remain parity-checked, and marks both wheels
with `allow_rep103_mismatch="true"` to suppress the validator's REP-103 warning.
Remove that flag (and swap the wheel Y signs) if you want a strict REP-103
mobile base instead.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (`diffbot.urdf.xacro` / `diffbot_controllers.yaml`) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | `base_link`, `left_wheel`, `right_wheel`, `caster_frontal_wheel`, `caster_rear_wheel` | Same 5 link names | Exact |
| Joints | 4 joints: 2 `continuous` wheels (`left_wheel_joint`, `right_wheel_joint`), 2 `fixed` casters | Same 4 joint names, parent/child links, types, origins, axes, and `continuous` limits (`effort=100`, `velocity=1.0`) | Exact |
| Kinematic tree | Root `base_link`; wheels and casters attached to `base_link` | Same TF tree | Exact |
| `<ros2_control>` | `mock_components/GenericSystem`; `left_wheel_joint`/`right_wheel_joint` command `velocity`, state `position` + `velocity` | Same plugin, joints, and command/state interfaces (split into one `<ros2_control>` component per actuator) | Interfaces exact; component grouping simplified |
| Controllers | `joint_state_broadcaster` + `diffbot_base_controller` (`diff_drive_controller/DiffDriveController`), mock hardware | Generated `controllers.yaml` with `joint_state_broadcaster` and `diffbot_base_controller`; geometry, odometry frames, velocity/acceleration limits, and nested `linear.x.*` / `angular.z.*` YAML mappings; `use_stamped_vel="true"` matches the `TwistStamped` edge | Matched (covariance diagonal arrays omitted) |
| Topics / compute | Upstream launch wires `spawner` with `-r ~/cmd_vel:=/cmd_vel`; docs publish `TwistStamped` on `/cmd_vel` | `teleop` → `diffbot_base_controller` edge on `/cmd_vel` (`geometry_msgs/msg/TwistStamped`, reliable) and generated controller remapping `~/cmd_vel:=/cmd_vel`; dashed `kind="kinematic"` edges visualize the TF tree only | Matched |
| Runtime smoke test | — | Generated launch started under ROS 2 Lyrical: `diffbot_base_controller` and `joint_state_broadcaster` both `active`; `/cmd_vel` advertised as `geometry_msgs/msg/TwistStamped` with 1 subscriber | Pass |

### Intentional simplifications

- Visual meshes are not used upstream; `graph2ros` emits equivalent primitive
  box/cylinder/sphere geometry with the same masses and joint frames. The
  upstream base visual Z offset (`0.025 m`) is not modeled.
- `graph2ros` emits one `<ros2_control>` block per actuator rather than a
  single named `DiffBot` system; the controller manager still loads the same
  mock-hardware interfaces.
- Controller covariance diagonal arrays are not included in the DOT example;
  core kinematics, odometry frames, limits, and stamped-twist selection are.
- `teleop_twist_keyboard` is marked `interactive="true"`; the generated launch
  file skips it when stdin is not a TTY (pass `enable_interactive_nodes:=true`
  to force it interactively) and logs the skip reason.

## Reproduce

```bash
graph2ros validate examples/ros2_control_diffbot/robot.dot
graph2ros build examples/ros2_control_diffbot/robot.dot --out /tmp/build_ros2_control_diffbot
graph2ros render examples/ros2_control_diffbot/robot.dot --out docs/assets/ros2_control_diffbot_graph.svg

xacro /tmp/build_ros2_control_diffbot/robot.urdf.xacro > /tmp/generated_ros2_control_diffbot.urdf
check_urdf /tmp/generated_ros2_control_diffbot.urdf
python -m py_compile /tmp/build_ros2_control_diffbot/robot.launch.py
graph2ros diff /tmp/build_ros2_control_diffbot/robot_manifest.json examples/ros2_control_diffbot/robot.dot
```
