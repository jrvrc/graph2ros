from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from typer.testing import CliRunner

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.cli import app
from graph2ros.generator import generate_artifacts
from graph2ros.gz_bridge import (
    GZ_TO_ROS,
    ROS_TO_GZ,
    ROS_TO_GZ_TYPE_MAP,
    build_gz_bridge,
)

REPO = Path(__file__).resolve().parents[1]
REQUIRED_KEYS = {
    "ros_topic_name",
    "gz_topic_name",
    "ros_type_name",
    "gz_type_name",
    "direction",
}


def _example(name: str):
    directory = REPO / "examples" / name
    catalog = directory / "catalog.yaml"
    return resolve_dot(
        directory / "robot.dot",
        load_catalog(catalog if catalog.is_file() else None),
    )


def test_gz_bridge_clock_only_for_empty_graph(tmp_path: Path) -> None:
    dot_path = tmp_path / "empty.dot"
    dot_path.write_text(
        'digraph empty { base_link [kind="link", frame="base_link", geometry="none"]; }',
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path)
    result = generate_artifacts(graph, tmp_path / "out", gz_bridge=True)
    payload = yaml.safe_load((result.output_dir / "gz_bridge.yaml").read_text())
    assert payload == [
        {
            "ros_topic_name": "/clock",
            "gz_topic_name": "/clock",
            "ros_type_name": "rosgraph_msgs/msg/Clock",
            "gz_type_name": "gz.msgs.Clock",
            "direction": GZ_TO_ROS,
        }
    ]
    assert result.warnings == []


def test_gz_bridge_deduplicates_topics_and_warns_on_unmapped(tmp_path: Path) -> None:
    graph = _example("turtlebot3_waffle_pi")
    result = generate_artifacts(graph, tmp_path / "out", gz_bridge=True)
    payload = yaml.safe_load(
        (result.output_dir / "gz_bridge.yaml").read_text(encoding="utf-8")
    )
    assert isinstance(payload, list)
    assert payload[0]["ros_topic_name"] == "/clock"
    for entry in payload:
        assert isinstance(entry, dict)
        assert set(entry) == REQUIRED_KEYS
        assert all(isinstance(value, str) and value for value in entry.values())
        assert entry["direction"] in {GZ_TO_ROS, ROS_TO_GZ}

    by_topic = {(entry["ros_topic_name"], entry["ros_type_name"]): entry for entry in payload}
    scan_key = ("/scan", "sensor_msgs/msg/LaserScan")
    assert scan_key in by_topic
    assert by_topic[scan_key]["gz_type_name"] == "gz.msgs.LaserScan"
    assert by_topic[scan_key]["direction"] == GZ_TO_ROS
    assert sum(1 for entry in payload if entry["ros_topic_name"] == "/scan") == 1

    odom_key = ("/odom", "nav_msgs/msg/Odometry")
    assert odom_key in by_topic
    assert by_topic[odom_key]["gz_type_name"] == "gz.msgs.Odometry"
    assert sum(1 for entry in payload if entry["ros_topic_name"] == "/odom") == 1

    assert ("/imu", "sensor_msgs/msg/Imu") in by_topic
    assert by_topic[("/imu", "sensor_msgs/msg/Imu")]["gz_type_name"] == "gz.msgs.IMU"
    image_key = ("/camera/image_raw", "sensor_msgs/msg/Image")
    assert image_key in by_topic
    assert by_topic[image_key]["gz_type_name"] == "gz.msgs.Image"

    warnings = "\n".join(result.warnings)
    assert "/map" in warnings and "OccupancyGrid" in warnings
    assert "/cmd_vel" in warnings and "TwistStamped" in warnings
    assert all(entry["ros_topic_name"] not in {"/map", "/cmd_vel"} for entry in payload)


def test_gz_bridge_mapping_table_and_command_direction(tmp_path: Path) -> None:
    urdf_edges = [
        ("geometry_msgs/msg/Twist", "/cmd_vel", ROS_TO_GZ),
        ("sensor_msgs/msg/CameraInfo", "/camera_info", GZ_TO_ROS),
        ("sensor_msgs/msg/FluidPressure", "/pressure", GZ_TO_ROS),
        ("tf2_msgs/msg/TFMessage", "/tf", GZ_TO_ROS),
        ("rosgraph_msgs/msg/Clock", "/clock", GZ_TO_ROS),
        ("sensor_msgs/msg/LaserScan", "/scan", GZ_TO_ROS),
        ("sensor_msgs/msg/Image", "/image", GZ_TO_ROS),
        ("sensor_msgs/msg/Imu", "/imu", GZ_TO_ROS),
        ("nav_msgs/msg/Odometry", "/odom", GZ_TO_ROS),
    ]
    lines = [
        "digraph bridge_test {",
        '  pub [kind="ros_node", pkg="demo", exec="pub"];',
        '  sub [kind="ros_node", pkg="demo", exec="sub"];',
    ]
    for index, (msg_type, topic, _) in enumerate(urdf_edges):
        lines.append(
            f'  pub -> sub [port="p{index}", topic="{topic}", msg_type="{msg_type}"];'
        )
    lines.append("}")
    dot_path = tmp_path / "bridge.dot"
    dot_path.write_text("\n".join(lines), encoding="utf-8")
    graph = resolve_dot(dot_path)
    result = build_gz_bridge(graph)
    assert result.warnings == []
    by_ros_type = {entry["ros_type_name"]: entry for entry in result.entries}
    assert set(by_ros_type) == set(ROS_TO_GZ_TYPE_MAP)
    assert by_ros_type["geometry_msgs/msg/Twist"]["gz_type_name"] == "gz.msgs.Twist"
    assert by_ros_type["geometry_msgs/msg/Twist"]["direction"] == ROS_TO_GZ
    assert by_ros_type["tf2_msgs/msg/TFMessage"]["gz_type_name"] == "gz.msgs.Pose_V"
    assert by_ros_type["sensor_msgs/msg/FluidPressure"]["gz_type_name"] == (
        "gz.msgs.FluidPressure"
    )
    # Edge /clock and the always-present /clock bridge entry deduplicate.
    assert sum(1 for entry in result.entries if entry["ros_topic_name"] == "/clock") == 1


def test_gz_bridge_topic_and_direction_overrides(tmp_path: Path) -> None:
    dot_path = tmp_path / "override.dot"
    dot_path.write_text(
        """
        digraph override {
          lidar [kind="lidar", frame="lidar", gz_topic="/world/scan_gz"];
          slam [kind="ros_node", pkg="slam_toolbox", exec="slam"];
          controller [kind="ros_node", pkg="demo", exec="ctrl"];
          teleop [kind="ros_node", pkg="demo", exec="teleop"];
          lidar -> slam [
            port="scan",
            topic="/scan",
            msg_type="sensor_msgs/msg/LaserScan",
            gz_topic="/edge/scan_override",
            gz_direction="ROS_TO_GZ"
          ];
          lidar -> controller [
            port="scan",
            topic="/scan_front",
            msg_type="sensor_msgs/msg/LaserScan"
          ];
          teleop -> controller [
            port="cmd_vel",
            topic="/cmd_vel",
            msg_type="geometry_msgs/msg/Twist"
          ];
        }
        """,
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path)
    entries = {entry["ros_topic_name"]: entry for entry in build_gz_bridge(graph).entries}
    assert entries["/scan"]["gz_topic_name"] == "/edge/scan_override"
    assert entries["/scan"]["direction"] == ROS_TO_GZ
    assert entries["/scan_front"]["gz_topic_name"] == "/world/scan_gz"
    assert entries["/scan_front"]["direction"] == GZ_TO_ROS
    assert entries["/cmd_vel"]["direction"] == ROS_TO_GZ

    # Node-level gz_topic override must not leak into generated node params.
    result = generate_artifacts(graph, tmp_path / "out", gz_bridge=True)
    lidar_params = yaml.safe_load(
        (result.output_dir / "params" / "lidar.yaml").read_text(encoding="utf-8")
    )
    assert "gz_topic" not in lidar_params["lidar"]["ros__parameters"]


def test_gz_bridge_cli_warns_and_flat_layout_when_flag_omitted(tmp_path: Path) -> None:
    runner = CliRunner()
    out_without = tmp_path / "without"
    result = runner.invoke(
        app,
        [
            "build",
            str(REPO / "examples" / "ros2_control_diffbot" / "robot.dot"),
            "--out",
            str(out_without),
        ],
    )
    assert result.exit_code == 0, result.output
    assert not (out_without / "gz_bridge.yaml").exists()
    assert (out_without / "robot.rviz").is_file()

    out_with = tmp_path / "with"
    result = runner.invoke(
        app,
        [
            "build",
            str(REPO / "examples" / "ros2_control_diffbot" / "robot.dot"),
            "--out",
            str(out_with),
            "--gz-bridge",
        ],
    )
    assert result.exit_code == 0, result.output
    assert (out_with / "gz_bridge.yaml").is_file()
    assert "Warning:" in result.output
    assert "TwistStamped" in result.output
    payload = yaml.safe_load((out_with / "gz_bridge.yaml").read_text())
    assert payload[0]["ros_topic_name"] == "/clock"


def test_gz_bridge_in_ros_package_adds_dependency(tmp_path: Path) -> None:
    graph = _example("ros2_control_diffbot")
    result = generate_artifacts(
        graph,
        tmp_path / "pkg",
        ros_pkg="diffbot_gz_bringup",
        gz_bridge=True,
    )
    assert (result.output_dir / "config" / "gz_bridge.yaml").is_file()
    assert not (result.output_dir / "gz_bridge.yaml").exists()
    root = ET.parse(result.output_dir / "package.xml").getroot()
    deps = {element.text for element in root.findall("exec_depend")}
    assert "ros_gz_bridge" in deps

    no_bridge = generate_artifacts(
        graph,
        tmp_path / "pkg_plain",
        ros_pkg="diffbot_plain_bringup",
    )
    assert not (no_bridge.output_dir / "config" / "gz_bridge.yaml").exists()
    plain_root = ET.parse(no_bridge.output_dir / "package.xml").getroot()
    plain_deps = {element.text for element in plain_root.findall("exec_depend")}
    assert "ros_gz_bridge" not in plain_deps


def test_gz_bridge_invalid_direction_warns_and_skips(tmp_path: Path) -> None:
    dot_path = tmp_path / "bad_direction.dot"
    dot_path.write_text(
        """
        digraph bad_direction {
          pub [kind="ros_node", pkg="demo", exec="pub"];
          sub [kind="ros_node", pkg="demo", exec="sub"];
          pub -> sub [
            port="cmd_vel",
            topic="/cmd_vel",
            msg_type="geometry_msgs/msg/Twist",
            gz_direction="SIDEWAYS"
          ];
        }
        """,
        encoding="utf-8",
    )
    result = build_gz_bridge(resolve_dot(dot_path))
    assert [entry["ros_topic_name"] for entry in result.entries] == ["/clock"]
    assert any("invalid gz_direction" in warning for warning in result.warnings)
