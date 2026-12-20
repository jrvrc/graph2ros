from __future__ import annotations

from pathlib import Path

import pytest
from typer.testing import CliRunner

from graph2ros.catalog import resolve_dot
from graph2ros.cli import app
from graph2ros.diff import diff_graphs
from graph2ros.generator import render_launch_py
from graph2ros.validator import parse_spatial, validate_graph


def make_dot(tmp_path: Path, body: str, name: str = "test_bot") -> Path:
    path = tmp_path / f"{name}.dot"
    path.write_text(f"digraph {name} {{\n{body}\n}}\n", encoding="utf-8")
    return path


def issues_for(tmp_path: Path, body: str, code: str) -> list:
    report = validate_graph(resolve_dot(make_dot(tmp_path, body)))
    return [issue for issue in report.issues if issue.code == code]


def test_slam_toolbox_and_amcl_tf_conflict(tmp_path: Path) -> None:
    body = """
    slam [kind="ros_node", pkg="slam_toolbox", exec="async_slam_toolbox_node"];
    amcl [kind="ros_node", pkg="nav2_amcl", exec="amcl"];
    """
    found = issues_for(tmp_path, body, "tf_conflict")
    assert found
    assert any("map -> odom" in issue.message for issue in found)
    assert any(issue.severity == "error" for issue in found)


@pytest.mark.parametrize("flag", [None, "true"])
def test_diff_drive_controller_and_ekf_odom_conflict(tmp_path: Path, flag: str | None) -> None:
    flag_attr = f'enable_odom_tf="{flag}",' if flag is not None else ""
    body = f"""
    ctrl [
      kind="ros_node",
      pkg="controller_manager",
      exec="spawner",
      controller_type="diff_drive_controller/DiffDriveController",
      {flag_attr}
    ];
    ekf [kind="ros_node", pkg="robot_localization", exec="ekf_node"];
    """
    found = issues_for(tmp_path, body, "tf_conflict")
    assert found
    assert any("odom -> base_link" in issue.message for issue in found)


def test_diff_drive_controller_disabling_odom_tf_avoids_ekf_conflict(tmp_path: Path) -> None:
    body = """
    ctrl [
      kind="ros_node",
      pkg="controller_manager",
      exec="spawner",
      controller_type="diff_drive_controller/DiffDriveController",
      enable_odom_tf="false"
    ];
    ekf [kind="ros_node", pkg="robot_localization", exec="ekf_node"];
    """
    assert issues_for(tmp_path, body, "tf_conflict") == []


@pytest.mark.parametrize(
    ("target_name", "target_attrs", "flag_name"),
    [
        (
            "nav2_controller",
            'pkg="nav2_controller", exec="controller_server",',
            "enable_stamped_cmd_vel",
        ),
        (
            "turtlebot3_node",
            'pkg="turtlebot3_node", exec="turtlebot3_ros",',
            "enable_stamped_cmd_vel",
        ),
        (
            "diffbot_base_controller",
            'pkg="controller_manager", exec="spawner", '
            'controller_type="diff_drive_controller/DiffDriveController",',
            "use_stamped_vel",
        ),
    ],
)
def test_twist_stamped_flag_mismatch(
    tmp_path: Path,
    target_name: str,
    target_attrs: str,
    flag_name: str,
) -> None:
    for value, expected in [(None, True), ("false", True), ("true", False)]:
        flag_attr = f'{flag_name}="{value}"' if value is not None else ""
        body = f"""
        teleop [kind="ros_node", pkg="teleop_twist_keyboard", exec="teleop_twist_keyboard"];
        {target_name} [kind="ros_node", {target_attrs} {flag_attr}];
        teleop -> {target_name} [
          port="cmd_vel",
          topic="/cmd_vel",
          msg_type="geometry_msgs/msg/TwistStamped",
          qos="reliable"
        ];
        """
        found = issues_for(tmp_path, body, "cmd_vel_stamp_mismatch")
        assert bool(found) is expected, (target_name, value, found)
        if value == "false":
            assert any(issue.severity == "error" for issue in found)
        if value is None:
            assert any(issue.severity == "warning" for issue in found)

    # Reverse direction: unstamped Twist with a stamped flag enabled is wrong.
    body = f"""
    teleop [kind="ros_node", pkg="teleop_twist_keyboard", exec="teleop_twist_keyboard"];
    {target_name} [kind="ros_node", {target_attrs} {flag_name}="true"];
    teleop -> {target_name} [
      port="cmd_vel",
      topic="/cmd_vel",
      msg_type="geometry_msgs/msg/Twist",
      qos="reliable"
    ];
    """
    found = issues_for(tmp_path, body, "cmd_vel_stamp_mismatch")
    assert any(issue.severity == "error" for issue in found)


def test_invalid_port_starting_with_slash(tmp_path: Path) -> None:
    body = """
    camera [kind="ros_node", pkg="camera_ros", exec="camera_node"];
    view [kind="ros_node", pkg="image_view", exec="image_view"];
    camera -> view [
      port="/image",
      topic="/camera/image_raw",
      msg_type="sensor_msgs/msg/Image"
    ];
    """
    found = issues_for(tmp_path, body, "invalid_port")
    assert found
    assert any("target_port" in issue.message or "remap" in issue.message for issue in found)

    fixed = make_dot(
        tmp_path,
        """
        camera [kind="ros_node", pkg="camera_ros", exec="camera_node"];
        view [kind="ros_node", pkg="image_view", exec="image_view"];
        camera -> view [
          port="image_raw",
          target_port="/image",
          topic="/camera/image_raw",
          msg_type="sensor_msgs/msg/Image"
        ];
        """,
        name="fixed_bot",
    )
    graph = resolve_dot(fixed)
    assert validate_graph(graph).valid
    edge = graph.edges[0]
    assert edge.source_port == "image_raw"
    assert edge.target_port == "/image"
    assert "('/image', '/camera/image_raw')" in render_launch_py(graph) or (
        '("/image", "/camera/image_raw")' in render_launch_py(graph)
    )


def test_cylinder_width_without_length_warns(tmp_path: Path) -> None:
    body = """
    base [kind="link", frame="base"];
    wheel [
      kind="motor",
      parent="base",
      frame="wheel",
      geometry="cylinder",
      radius="0.05",
      width="0.03",
      axis="0,0,1",
      joint_type="continuous"
    ];
    """
    found = issues_for(tmp_path, body, "geometry_attr_typo")
    assert found
    assert any(issue.severity == "warning" and issue.node == "wheel" for issue in found)

    fixed = make_dot(
        tmp_path,
        body.replace('width="0.03"', 'length="0.03"'),
        name="fixed_cylinder",
    )
    graph = resolve_dot(fixed)
    report = validate_graph(graph)
    assert not [issue for issue in report.issues if issue.code == "geometry_attr_typo"]
    assert graph.node_map["wheel"].urdf is not None
    assert float(graph.node_map["wheel"].urdf.length) == pytest.approx(0.03)


def test_rep103_wheel_side_warning_and_suppression(tmp_path: Path) -> None:
    body = """
    base [kind="link", frame="base"];
    left_wheel [
      kind="motor", parent="base", frame="left_wheel",
      xyz="0,-0.1,0", axis="0,1,0", joint_type="continuous",
      geometry="cylinder", radius="0.05", length="0.03"
    ];
    right_wheel [
      kind="motor", parent="base", frame="right_wheel",
      xyz="0,0.1,0", axis="0,1,0", joint_type="continuous",
      geometry="cylinder", radius="0.05", length="0.03"
    ];
    """
    found = issues_for(tmp_path, body, "rep103_wheel_side_mismatch")
    assert {issue.node for issue in found} == {"left_wheel", "right_wheel"}
    assert all(issue.severity == "warning" for issue in found)

    correct = make_dot(
        tmp_path,
        """
        base [kind="link", frame="base"];
        left_wheel [
          kind="motor", parent="base", frame="left_wheel",
          xyz="0,0.1,0", axis="0,1,0", joint_type="continuous",
          geometry="cylinder", radius="0.05", length="0.03"
        ];
        right_wheel [
          kind="motor", parent="base", frame="right_wheel",
          xyz="0,-0.1,0", axis="0,1,0", joint_type="continuous",
          geometry="cylinder", radius="0.05", length="0.03"
        ];
        """,
        name="correct_wheels",
    )
    assert validate_graph(resolve_dot(correct)).valid
    assert not [
        issue
        for issue in validate_graph(resolve_dot(correct)).issues
        if issue.code == "rep103_wheel_side_mismatch"
    ]

    suppressed = make_dot(
        tmp_path,
        body.replace(
            'geometry="cylinder", radius="0.05", length="0.03"',
            'geometry="cylinder", radius="0.05", length="0.03", '
            'allow_rep103_mismatch="true"',
        ),
        name="suppressed_wheels",
    )
    graph = resolve_dot(suppressed)
    assert graph.node_map["left_wheel"].props["allow_rep103_mismatch"] == "true"
    assert "allow_rep103_mismatch" not in graph.node_map["left_wheel"].params
    report = validate_graph(graph)
    assert not [issue for issue in report.issues if issue.code == "rep103_wheel_side_mismatch"]


def test_scientific_notation_spatial_values(tmp_path: Path) -> None:
    assert parse_spatial("0,-0.0997,-2.044881182297852e-11") == pytest.approx(
        (0.0, -0.0997, -2.044881182297852e-11)
    )
    dot = make_dot(
        tmp_path,
        """
        base [kind="link", frame="base"];
        sensor [
          kind="imu",
          parent="base",
          frame="sensor",
          xyz="0,-0.0997,-2.044881182297852e-11",
          rpy="0,0,0",
          box="1e-1,2e-1,3e-1"
        ];
        """,
    )
    graph = resolve_dot(dot)
    sensor = graph.node_map["sensor"]
    assert sensor.xyz == pytest.approx((0.0, -0.0997, -2.044881182297852e-11))
    assert sensor.box == pytest.approx((0.1, 0.2, 0.3))
    report = validate_graph(graph)
    assert report.valid
    assert not [issue for issue in report.issues if issue.code == "invalid_spatial"]


def test_kinematic_edges_are_preserved_but_excluded_from_runtime_behavior(
    tmp_path: Path,
) -> None:
    dot = make_dot(
        tmp_path,
        """
        base [kind="link", frame="base"];
        child [kind="link", parent="base", frame="child"];
        base -> child [
          kind="kinematic",
          style="dashed",
          color="#94a3b8",
          arrowhead=none,
          msg_type="bogus/msg",
          qos="does_not_exist",
          topic="/should/not/remap"
        ];
        """,
    )
    graph = resolve_dot(dot)
    kinematic = next(edge for edge in graph.edges if edge.kind == "kinematic")
    assert kinematic.source == "base" and kinematic.target == "child"
    assert kinematic.msg_type is None
    assert kinematic.qos is None
    assert kinematic.topic is None
    assert kinematic.props["style"] == "dashed"
    assert kinematic.props["arrowhead"] == "none"

    report = validate_graph(graph)
    assert report.valid
    assert not [
        issue
        for issue in report.issues
        if issue.code in {"unknown_qos", "msg_type_mismatch", "qos_incompatible"}
    ]
    assert "/should/not/remap" not in render_launch_py(graph)

    changed = graph.model_copy(deep=True)
    next(edge for edge in changed.edges if edge.kind == "kinematic").label = "changed"
    assert diff_graphs(graph, changed).actions == []
    removed = graph.model_copy(deep=True)
    removed.edges = [edge for edge in removed.edges if edge.kind != "kinematic"]
    assert diff_graphs(graph, removed).actions == []


def test_cli_strict_treats_warnings_as_errors(tmp_path: Path) -> None:
    dot = make_dot(
        tmp_path,
        """
        base [kind="link", frame="base"];
        left_wheel [
          kind="motor", parent="base", frame="left_wheel",
          xyz="0,-0.1,0", axis="0,1,0", joint_type="continuous",
          geometry="cylinder", radius="0.05", length="0.03"
        ];
        """,
    )
    runner = CliRunner()
    normal = runner.invoke(app, ["validate", str(dot)])
    assert normal.exit_code == 0
    strict = runner.invoke(app, ["validate", str(dot), "--strict"])
    assert strict.exit_code == 1
    assert "rep103_wheel_side_mismatch" in strict.output
    strict_json = runner.invoke(app, ["validate", str(dot), "--strict", "--json"])
    assert strict_json.exit_code == 1
    assert '"valid": false' in strict_json.output
