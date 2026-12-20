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
  locally with VTK from the expanded upstream URDF's `<visual>` STL meshes only
  (`waffle_pi_base.stl`, `left_tire.stl`, `right_tire.stl`, `lds.stl`) with
  smooth normals and the upstream `light_black`/`dark` material colors;
  `<collision>` meshes/boxes are not used. Upstream `camera_link` has no
  `<visual>` geometry, so no camera mesh is rendered. No upstream photo or
  screenshot is vendored.

> **Graphviz `width`/`height` note:** the earlier oversized `#ede9fe` node bug
> came from ROS `width="640"` / `height="480"` camera parameters in the DOT
> node, which Graphviz interpreted as node dimensions in inches. Those
> Graphviz-reserved attributes are intentionally absent from this example.

## Parity check (upstream vs. `graph2ros`)

| Aspect | Upstream (`turtlebot3_waffle_pi.urdf` + bringup/nav packages) | `graph2ros` output | Result |
| --- | --- | --- | --- |
| Links | 11 links: `base_footprint`, `base_link`, `wheel_left_link`, `wheel_right_link`, `caster_back_left_link`, `caster_back_right_link`, `imu_link`, `base_scan`, `camera_link`, `camera_rgb_frame`, `camera_rgb_optical_frame` | Same 11 link names and TF frames | Exact |
| Joints / TF tree | 10 joints with exact names, types (`continuous` wheels, `fixed` others), parents/children, origins, RPY, and axes | Same 10 joint names, types, parents/children, origins, RPY, and axes | Exact |
| Joint limits | Wheels are `continuous` without `<limit>` tags | Wheels are `continuous` with generated default `<limit effort="100" velocity="20">` | Minor: default limit attributes added |
| `<ros2_control>` | None — `turtlebot3_node` drives Dynamixel wheels directly via OpenCR/Dynamixel SDK and publishes `/joint_states` | None for wheels (`tb3_wheel` catalog kind is an actuator with a control port but no `ros2_control` spec); no controller_manager launch | Matched (no ros2_control) |
| Actuators / controller | `turtlebot3_node` (`turtlebot3_node/turtlebot3_ros`) accepts `/cmd_vel` and publishes `/odom`, `/joint_states`; odometry also broadcasts `odom → base_footprint` | Same node; edges from `turtlebot3_node` to wheel actuators and `/cmd_vel` (`TwistStamped`, `enable_stamped_cmd_vel=true`); `nav2_controller` also sets `enable_stamped_cmd_vel=true` for Jazzy and newer distros | Matched |
| LiDAR | `base_scan` frame; LDS-01 driver publishes `/scan` (`LaserScan`) | `base_scan` frame; `hls_lfcd_lds_driver/hlds_laser_publisher`; `/scan` edge (`LaserScan`, `sensor_data` best-effort) | Matched |
| IMU | `imu_link`; `turtlebot3_node` publishes `/imu` (`Imu`) | `imu_link` TF frame; `/imu` edge to `turtlebot3_node` (`Imu`, `sensor_data`) | Matched |
| RGB camera | `camera_link` → `camera_rgb_frame` → `camera_rgb_optical_frame`; upstream `camera.launch.py` uses `camera_ros` (`camera::CameraNode`) and optional `image_view` remapping `/image` → `/camera/image_raw` | Same TF chain; `camera_ros/camera_node` references `camera_rgb_optical_frame`; edge uses source port `image_raw` and subscriber remap `target_port="/image"` on `/camera/image_raw` (`Image`, `sensor_data`) | Matched; camera_info documented in node label (not a separate edge) |
| SLAM / Nav wiring | `slam_toolbox` consumes `/scan` + `/odom` and publishes `/map` (mapping mode); localization mode uses `map_server` + `amcl` instead | Active graph is **mapping mode**: `slam_toolbox` publishes `/map` (`OccupancyGrid`, `transient_local`) to `nav2_controller`; `/scan`, `/odom`, and `/cmd_vel` (`TwistStamped`, reliable) match. `slam_toolbox` and `amcl` are never active together | Matched (Nav2 stack condensed to `controller_server`; localization mode below) |
| Runtime smoke test | Upstream bringup packages (`turtlebot3_node`, `hls_lfcd_lds_driver`, `camera_ros`, `image_view`, `nav2_*`) are not installed in this environment | Static: `xacro`, `check_urdf`, `py_compile`, `ros2 launch --show-args`, and dry-run reconciler verified | Static only |

### Mapping vs. localization mode

The active DOT graph is **mapping mode** (`slam_toolbox` only). In ROS 2,
`slam_toolbox` and `amcl` both broadcast `map -> odom`, so they must not run
together; `graph2ros validate` flags that as a `tf_conflict`. A mutually
exclusive localization-mode wiring replaces `slam_toolbox` with a map server
and `amcl`:

```dot
// Alternate localization-mode wiring (mutually exclusive with slam_toolbox):
map_server [kind="ros_node", pkg="nav2_map_server", exec="map_server", managed="true"];
amcl [kind="ros_node", pkg="nav2_amcl", exec="amcl", managed="true"];

map_server -> amcl [
  label="map", port="map", topic="/map",
  msg_type="nav_msgs/msg/OccupancyGrid", qos="transient_local"
];
base_scan -> amcl [
  label="scan", port="scan", topic="/scan",
  msg_type="sensor_msgs/msg/LaserScan", qos="sensor_data"
];
turtlebot3_node -> amcl [
  label="odom", port="odom", topic="/odom",
  msg_type="nav_msgs/msg/Odometry", qos="reliable"
];
map_server -> nav2_controller [
  label="map", port="map", topic="/map",
  msg_type="nav_msgs/msg/OccupancyGrid", qos="transient_local"
];
```

With `amcl` broadcasting `map -> odom`, remove `slam_toolbox` and its `/map`
edge rather than adding `amcl` alongside it. Dashed `kind="kinematic"` edges in
the active example are visual-only TF links; they do not create DDS remappings
or reconcile actions.

### Intentional simplifications

- Visual/collision mesh geometry is replaced by primitive boxes/cylinders and
  empty frame links with matching TF transforms; `camera_link` has a small
  placeholder mass (`0.020 kg`) where upstream omits `<inertial>`.
- The Nav2 bringup stack is represented by the key compute node
  (`controller_server`) and its topic wiring rather than every Nav2 lifecycle
  node; velocity smoothing between `controller_server` and `/cmd_vel` is
  collapsed into the `nav2_controller → turtlebot3_node` edge.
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
