# TurtleBot3 Waffle Pi

Two-wheel differential-drive research robot with rear casters, LDS-01 LiDAR,
IMU, Raspberry Pi RGB camera, and SLAM/Nav2 topic wiring.

| Upstream robot (locally rendered) | `graph2ros` DOT graph |
| :---: | :---: |
| <a href="../../docs/assets/turtlebot3_waffle_pi_robot.png"><img src="../../docs/assets/turtlebot3_waffle_pi_robot.png" width="280" alt="TurtleBot3 Waffle Pi rendered from upstream visual STL meshes"></a> | <a href="../../docs/assets/turtlebot3_waffle_pi_graph.svg"><img src="../../docs/assets/turtlebot3_waffle_pi_graph.svg" width="540" alt="TurtleBot3 Waffle Pi DOT graph"></a><br>[View full-size SVG](../../docs/assets/turtlebot3_waffle_pi_graph.svg) |

## Upstream source

- **Repository:** <https://github.com/ROBOTIS-GIT/turtlebot3>
- **Branch / commit:** `lyrical` @ `b29229d27a3d362132aff7665d3d249759c15bcb`
- **Target:** `turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf`,
  `turtlebot3_bringup`, `turtlebot3_node`, and
  `turtlebot3_navigation2/param/waffle_pi.yaml`
- **License:** Apache-2.0
- **Robot image:** `docs/assets/turtlebot3_waffle_pi_robot.png` was rendered
  locally with VTK from the expanded upstream URDF's `<visual>` geometry and
  visual STL meshes (`waffle_pi_base.stl`, `left_tire.stl`, `right_tire.stl`,
  `lds.stl`) with smooth normals and the upstream `light_black`/`dark` material
  colors; `<collision>` meshes/boxes are not used. Upstream has no visual mesh
  for `camera_link`, so the render adds a small dark camera module (body + lens)
  at the `camera_link` frame to make the front camera visible. No upstream photo
  or screenshot is vendored.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (`turtlebot3_waffle_pi.urdf` + bringup/nav packages) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | 11 links: `base_footprint`, `base_link`, `wheel_left_link`, `wheel_right_link`, `caster_back_left_link`, `caster_back_right_link`, `imu_link`, `base_scan`, `camera_link`, `camera_rgb_frame`, `camera_rgb_optical_frame` | Same 11 link names and TF frames | Exact |
| Joints / TF tree | 10 joints with exact names, types (`continuous` wheels, `fixed` others), parents/children, origins, RPY, and axes | Same 10 joint names, types, parents/children, origins, RPY, and axes | Exact |
| Joint limits | Wheels are `continuous` without `<limit>` tags | Wheels are `continuous` with generated default `<limit effort="100" velocity="20">` | Minor: default limit attributes added |
| `<ros2_control>` | None — `turtlebot3_node` drives Dynamixel wheels directly via OpenCR/Dynamixel SDK and publishes `/joint_states` | None for wheels (`tb3_wheel` catalog kind is an actuator with a control port but no `ros2_control` spec); no controller_manager launch | Matched (no ros2_control) |
| Actuators / controller | `turtlebot3_node` (`turtlebot3_node/turtlebot3_ros`) accepts `/cmd_vel` and publishes `/odom`, `/joint_states`; odometry also broadcasts `odom → base_footprint` | Same node; edges from `turtlebot3_node` to wheel actuators and `/cmd_vel` (`TwistStamped`, `enable_stamped_cmd_vel=true`) | Matched |
| LiDAR | `base_scan` frame; LDS-01 driver publishes `/scan` (`LaserScan`) | `base_scan` frame; `hls_lfcd_lds_driver/hlds_laser_publisher`; `/scan` edge (`LaserScan`, `sensor_data` best-effort) | Matched |
| IMU | `imu_link`; `turtlebot3_node` publishes `/imu` (`Imu`) | `imu_link` TF frame; `/imu` edge to `turtlebot3_node` (`Imu`, `sensor_data`) | Matched |
| RGB camera | `camera_link` → `camera_rgb_frame` → `camera_rgb_optical_frame`; upstream `camera.launch.py` uses `camera_ros` (`camera::CameraNode`) and optional `image_view` remapping `/image` → `/camera/image_raw` | Same TF chain; `camera_ros/camera_node` and `image_view` nodes wired on `/camera/image_raw` (`Image`, `sensor_data`) | Matched; camera_info documented in node label (not a separate edge) |
| SLAM / Nav wiring | `slam_toolbox` consumes `/scan` + `/odom` and publishes `/map`; Nav2 uses AMCL + controller server with `/scan`, `/odom`, `/map`, and `/cmd_vel`; map uses transient-local QoS | Matching topic edges: `/scan`, `/odom`, `/map` (`OccupancyGrid`, `transient_local`), `/cmd_vel` (`TwistStamped`, reliable) | Matched (Nav2 stack condensed to `amcl` + `controller_server`) |
| Runtime smoke test | Upstream bringup packages (`turtlebot3_node`, `hls_lfcd_lds_driver`, `camera_ros`, `image_view`, `nav2_*`) are not installed in this environment | Static: `xacro`, `check_urdf`, `py_compile`, `ros2 launch --show-args`, and dry-run reconciler verified | Static only |

### Intentional simplifications

- Visual/collision mesh geometry is replaced by primitive boxes/cylinders and
  empty frame links with matching TF transforms; `camera_link` has a small
  placeholder mass (`0.020 kg`) where upstream omits `<inertial>`.
- The Nav2 bringup stack is represented by the key compute nodes
  (`amcl`, `controller_server`) and their topic wiring rather than every Nav2
  lifecycle node; velocity smoothing between `controller_server` and
  `/cmd_vel` is collapsed into the `controller_server → turtlebot3_node` edge.
- `turtlebot3_node` auxiliary outputs `/battery_state`,
  `/sensor_state`, `/magnetic_field`, and `/joint_states` are published by the
  node but not drawn as separate consumer edges; `joint_states` feeds
  `robot_state_publisher` generated by the launch template.
- Bringup parameter files (`wheels`, `motors`, `opencr`, `sensors`, `diff_drive_controller`
  odometry block) are represented only by `enable_stamped_cmd_vel` in the
  example node parameters.

## Reproduce

```bash
graph2ros validate examples/turtlebot3_waffle_pi/robot.dot --catalog examples/turtlebot3_waffle_pi/catalog.yaml
graph2ros build examples/turtlebot3_waffle_pi/robot.dot --catalog examples/turtlebot3_waffle_pi/catalog.yaml --out /tmp/build_turtlebot3_waffle_pi
graph2ros render examples/turtlebot3_waffle_pi/robot.dot --out docs/assets/turtlebot3_waffle_pi_graph.svg

xacro /tmp/build_turtlebot3_waffle_pi/robot.urdf.xacro > /tmp/generated_turtlebot3_waffle_pi.urdf
check_urdf /tmp/generated_turtlebot3_waffle_pi.urdf
python -m py_compile /tmp/build_turtlebot3_waffle_pi/robot.launch.py
graph2ros diff /tmp/build_turtlebot3_waffle_pi/robot_manifest.json examples/turtlebot3_waffle_pi/robot.dot --catalog examples/turtlebot3_waffle_pi/catalog.yaml
```
