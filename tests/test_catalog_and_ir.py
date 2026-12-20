from __future__ import annotations

from pathlib import Path

import pytest

from graph2ros.catalog import deep_merge, load_catalog, resolve_dot, resolve_graph
from graph2ros.dot_loader import load_dot
from graph2ros.errors import CatalogError
from graph2ros.ir import RobotGraphIR

REPO = Path(__file__).resolve().parents[1]
EXAMPLE = REPO / "examples" / "diff_drive" / "robot.dot"


def write_dot(tmp_path: Path, name: str, text: str) -> Path:
    path = tmp_path / name
    path.write_text(text, encoding="utf-8")
    return path


def test_builtin_catalog_loads_and_example_resolves() -> None:
    catalog = load_catalog()
    assert "lidar" in catalog.kinds
    assert catalog.qos_profiles["sensor_data"]["reliability"] == "best_effort"

    ir = resolve_dot(EXAMPLE, catalog)
    assert isinstance(ir, RobotGraphIR)
    assert ir.name == "diff_drive_bot"
    assert [node.name for node in ir.nodes][0] == "base_link"
    assert len(ir.nodes) == 11
    assert len(ir.edges) == 13
    assert set(ir.qos_profiles) == {"sensor_data", "reliable", "transient_local"}
    assert {cluster.name for cluster in ir.clusters} == {
        "cluster_body",
        "cluster_sensors",
        "cluster_actuators",
        "cluster_compute",
    }
    assert ir.clusters[1].label == "Sensors"

    base = ir.node_map["base_link"]
    assert base.kind == "link"
    assert base.category == "structural"
    assert base.frame_id == "base_link"
    assert base.box == (0.4, 0.3, 0.12)
    assert base.mass == 5.0
    assert base.urdf is not None
    assert base.urdf.geometry == "box"
    assert base.urdf.size == (0.4, 0.3, 0.12)

    lidar = ir.node_map["lidar_front"]
    assert lidar.group == "cluster_sensors"
    assert lidar.parent == "base_link"
    assert lidar.frame_id == "lidar_front"
    assert lidar.frame == "lidar_front"
    assert lidar.xyz == (0.16, 0.0, 0.12)
    assert lidar.rpy == (0.0, 0.0, 0.0)
    assert lidar.pkg == "rplidar_ros"
    assert lidar.executable == "rplidar_node"
    assert lidar.params["frame_id"] == "lidar_front"
    assert lidar.params["rate"] == 10
    assert lidar.props["rate"] == "10"
    assert lidar.urdf is not None
    assert lidar.urdf.geometry == "cylinder"
    assert lidar.urdf.radius == pytest.approx(0.035)
    assert lidar.urdf.length == pytest.approx(0.04)
    scan_port = lidar.get_port("scan", "output")
    assert scan_port is not None
    assert scan_port.msg_type == "sensor_msgs/msg/LaserScan"
    assert scan_port.qos == "sensor_data"
    assert scan_port.topic == "/sensors/lidar_front/scan"
    assert scan_port.qos_profile is not None
    assert scan_port.qos_profile.reliability == "best_effort"

    motor = ir.node_map["wheel_left"]
    assert motor.category == "actuator"
    assert motor.urdf is not None
    assert motor.urdf.joint_type == "continuous"
    assert motor.urdf.axis == (0.0, 0.0, 1.0)
    assert motor.urdf.radius == pytest.approx(0.05)
    assert motor.urdf.length == pytest.approx(0.03)
    assert motor.ros2_control is not None
    assert motor.ros2_control.hardware_plugin == "mock_components/GenericSystem"
    assert motor.ros2_control.command_interfaces == ["velocity"]
    velocity = motor.get_port("velocity", "input")
    assert velocity is not None
    assert velocity.kind == "control"
    assert velocity.interface == "velocity"
    assert velocity.unit == "rad/s"
    assert velocity.msg_type is None

    ctrl = ir.node_map["diff_drive_ctrl"]
    assert ctrl.category == "node"
    assert ctrl.frame_id is None
    assert ctrl.pkg == "controller_manager"
    assert ctrl.executable == "spawner"
    assert ctrl.params["controller_type"] == "diff_drive_controller/DiffDriveController"
    assert ctrl.params["wheel_separation"] == pytest.approx(0.33)
    assert ctrl.props["wheel_radius"] == "0.05"
    assert ir.node_map["slam"].managed is True
    assert ir.node_map["teleop"].managed is False


def test_example_edges_resolve_topics_and_control_interfaces() -> None:
    ir = resolve_dot(EXAMPLE)
    edges = {(edge.source, edge.target): edge for edge in ir.edges}

    teleop = edges[("teleop", "diff_drive_ctrl")]
    assert teleop.kind == "topic"
    assert teleop.port == "cmd_vel"
    assert teleop.msg_type == "geometry_msgs/msg/TwistStamped"
    assert teleop.qos == "reliable"
    assert teleop.topic == "/cmd_vel"
    assert teleop.qos_profile is not None
    assert teleop.qos_profile.reliability == "reliable"

    scan = edges[("lidar_front", "slam")]
    assert scan.kind == "topic"
    assert scan.source_port == "scan"
    assert scan.target_port == "scan"
    assert scan.msg_type == "sensor_msgs/msg/LaserScan"
    assert scan.qos == "sensor_data"
    assert scan.topic == "/sensors/lidar_front/scan"

    for wheel in ("wheel_left", "wheel_right"):
        control = edges[("diff_drive_ctrl", wheel)]
        assert control.kind == "control"
        assert control.source_port is None
        assert control.target_port == "velocity"
        assert control.interface == "velocity"
        assert control.msg_type is None
        assert control.qos is None
        assert control.topic is None


def test_edge_level_overrides_and_custom_attributes(tmp_path: Path) -> None:
    dot = write_dot(
        tmp_path,
        "overrides.dot",
        """digraph overrides {
          a [kind="ros_node", pkg="pkg_a", exec="node_a", custom_node="kept"];
          b [kind="ros_node", pkg="pkg_b", exec="node_b"];
          a -> b [port="out", label="custom", topic="/chosen/topic",
                  msg_type="std_msgs/msg/String", qos="reliable", custom_edge="kept"];
        }
        """,
    )
    ir = resolve_dot(dot)
    node = ir.node_map["a"]
    assert node.props["custom_node"] == "kept"
    assert node.params["custom_node"] == "kept"
    edge = ir.edges[0]
    assert edge.kind == "topic"
    assert edge.topic == "/chosen/topic"
    assert edge.msg_type == "std_msgs/msg/String"
    assert edge.qos == "reliable"
    assert edge.source_port == "out"
    assert edge.target_port == "out"
    assert edge.props["custom_edge"] == "kept"


def test_catalog_deep_merge_and_user_overrides(tmp_path: Path) -> None:
    assert deep_merge({"a": {"b": 1, "c": 2}}, {"a": {"b": 9}}) == {"a": {"b": 9, "c": 2}}
    user = tmp_path / "catalog.yaml"
    user.write_text(
        """version: 1
kinds:
  lidar:
    outputs:
      scan:
        topic: "/scan/{name}"
        msg_type: custom_msgs/msg/Scan
  custom_sensor:
    category: sensor
    driver_pkg: custom_pkg
    driver_exec: custom_exec
    frame: "{name}"
    urdf:
      joint_type: fixed
      geometry: box
      size: [0.1, 0.2, 0.3]
      mass: 0.1
    default_params:
      frame_id: "{frame}"
      rate: 5
    outputs:
      data:
        msg_type: std_msgs/msg/String
        qos: reliable
        topic: "/custom/{name}/data"
qos_profiles:
  reliable:
    depth: 20
""",
        encoding="utf-8",
    )
    catalog = load_catalog(user)
    # Base fields survive the deep merge.
    assert catalog.kinds["lidar"]["driver_pkg"] == "rplidar_ros"
    assert catalog.kinds["lidar"]["outputs"]["scan"]["qos"] == "sensor_data"
    assert catalog.kinds["lidar"]["outputs"]["scan"]["msg_type"] == "custom_msgs/msg/Scan"
    assert catalog.kinds["lidar"]["outputs"]["scan"]["topic"] == "/scan/{name}"
    assert catalog.kinds["custom_sensor"]["category"] == "sensor"
    assert catalog.qos_profiles["reliable"]["depth"] == 20
    assert catalog.qos_profiles["reliable"]["reliability"] == "reliable"

    dot = write_dot(
        tmp_path,
        "custom.dot",
        """digraph custom_bot {
          lidar1 [kind="lidar", parent="base", frame="lidar1", xyz="0,0,0"];
          base [kind="link", frame="base", box="0.5,0.5,0.1", mass="1.0"];
          sensor1 [kind="custom_sensor", parent="base", xyz="0.1,0,0.2"];
          sink [kind="ros_node", pkg="sink_pkg", exec="sink_node"];
          lidar1 -> sink [port="scan"];
          sensor1 -> sink [port="data"];
        }
        """,
    )
    ir = resolve_dot(dot, catalog)
    lidar = ir.node_map["lidar1"]
    scan = lidar.get_port("scan")
    assert scan is not None
    assert scan.topic == "/scan/lidar1"
    assert scan.msg_type == "custom_msgs/msg/Scan"
    assert scan.qos == "sensor_data"
    sensor = ir.node_map["sensor1"]
    assert sensor.category == "sensor"
    assert sensor.pkg == "custom_pkg"
    assert sensor.executable == "custom_exec"
    assert sensor.params["rate"] == 5
    data_port = sensor.get_port("data")
    assert data_port is not None
    assert data_port.topic == "/custom/sensor1/data"
    assert data_port.qos == "reliable"
    assert ir.qos_profiles["reliable"].depth == 20


def test_catalog_load_errors(tmp_path: Path) -> None:
    bad_yaml = tmp_path / "bad.yaml"
    bad_yaml.write_text("kinds: [not, a, mapping]\n", encoding="utf-8")
    with pytest.raises(CatalogError):
        load_catalog(bad_yaml)

    bad_top = tmp_path / "bad_top.yaml"
    bad_top.write_text("- just\n- a\n- list\n", encoding="utf-8")
    with pytest.raises(CatalogError):
        load_catalog(bad_top)

    missing = tmp_path / "missing.yaml"
    with pytest.raises(CatalogError):
        load_catalog(missing)


def test_unknown_kind_resolves_but_is_flagged_by_validator(tmp_path: Path) -> None:
    dot = write_dot(
        tmp_path,
        "unknown_kind.dot",
        """digraph unknown_kind {
          thing [kind="mystery", parent="base", frame="thing", xyz="0,0,0"];
          base [kind="link", frame="base"];
        }
        """,
    )
    raw = load_dot(dot)
    ir = resolve_graph(raw, load_catalog())
    assert ir.node_map["thing"].kind == "mystery"
    assert ir.node_map["thing"].frame_id == "thing"
    assert ir.node_map["thing"].urdf is None
