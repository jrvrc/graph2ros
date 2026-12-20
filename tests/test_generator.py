from __future__ import annotations

import ast
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from typer.testing import CliRunner

from graph2ros.catalog import resolve_dot
from graph2ros.cli import app
from graph2ros.generator import (
    generate_artifacts,
    render_controllers_yaml,
    render_launch_py,
    render_urdf,
)
from graph2ros.ir import RobotGraphIR

REPO = Path(__file__).resolve().parents[1]
EXAMPLE = REPO / "examples" / "diff_drive" / "robot.dot"


def test_generate_artifacts_example(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    result = generate_artifacts(graph, tmp_path / "out")

    expected = {
        "robot_manifest.json",
        "robot.urdf.xacro",
        "controllers.yaml",
        "robot.launch.py",
        "params/lidar_front.yaml",
        "params/camera_front.yaml",
        "params/imu_base.yaml",
        "params/teleop.yaml",
        "params/diff_drive_ctrl.yaml",
        "params/ekf_odom.yaml",
        "params/slam.yaml",
        "params/vision_node.yaml",
    }
    relative_files = {str(path.relative_to(result.output_dir)) for path in result.files}
    assert expected <= relative_files
    assert result.manifest_path == result.output_dir / "robot_manifest.json"
    for relative in expected:
        assert (result.output_dir / relative).is_file()

    # Manifest parses as JSON and round-trips through the Pydantic IR.
    manifest_payload = json.loads((result.output_dir / "robot_manifest.json").read_text())
    assert manifest_payload["name"] == "diff_drive_bot"
    loaded = RobotGraphIR.model_validate(manifest_payload)
    assert loaded.name == graph.name
    assert len(loaded.nodes) == len(graph.nodes)
    assert loaded.node_map["lidar_front"].frame_id == "lidar_front"
    assert loaded.node_map["lidar_front"].executable == "rplidar_node"
    assert loaded.node_map["lidar_front"].params["rate"] == 10
    assert loaded.node_map["slam"].managed is True
    assert len(loaded.edges) == 8


def test_controllers_yaml_is_valid_and_describes_control(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    generate_artifacts(graph, tmp_path)
    payload = yaml.safe_load((tmp_path / "controllers.yaml").read_text())

    manager = payload["controller_manager"]["ros__parameters"]
    assert manager["update_rate"] == 100
    assert manager["joint_state_broadcaster"]["type"] == (
        "joint_state_broadcaster/JointStateBroadcaster"
    )
    assert manager["diff_drive_controller"]["type"] == (
        "diff_drive_controller/DiffDriveController"
    )
    drive_params = payload["diff_drive_controller"]["ros__parameters"]
    assert drive_params["left_wheel_names"] == ["wheel_left_joint"]
    assert drive_params["right_wheel_names"] == ["wheel_right_joint"]
    assert drive_params["wheel_separation"] == pytest.approx(0.33)
    assert drive_params["wheel_radius"] == pytest.approx(0.05)
    assert drive_params["use_stamped_vel"] is True
    assert payload["joint_state_broadcaster"]["ros__parameters"] == {}


def test_controllers_yaml_uses_unstamped_vel_for_twist_cmd_vel() -> None:
    graph = resolve_dot(EXAMPLE)
    desired = graph.model_copy(deep=True)
    edge = next(
        edge
        for edge in desired.edges
        if edge.source == "teleop" and edge.target == "diff_drive_ctrl"
    )
    edge.msg_type = "geometry_msgs/msg/Twist"
    payload = yaml.safe_load(render_controllers_yaml(desired))
    drive_params = payload["diff_drive_controller"]["ros__parameters"]
    assert drive_params["use_stamped_vel"] is False


def test_node_params_yaml_is_valid(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    generate_artifacts(graph, tmp_path)
    lidar = yaml.safe_load((tmp_path / "params" / "lidar_front.yaml").read_text())
    assert lidar["lidar_front"]["ros__parameters"] == {
        "frame_id": "lidar_front",
        "rate": 10,
    }
    ctrl = yaml.safe_load((tmp_path / "params" / "diff_drive_ctrl.yaml").read_text())
    params = ctrl["diff_drive_ctrl"]["ros__parameters"]
    assert params["controller_type"] == "diff_drive_controller/DiffDriveController"
    assert params["wheel_separation"] == pytest.approx(0.33)
    assert params["wheel_radius"] == pytest.approx(0.05)


def test_urdf_xacro_is_valid_xml_and_contains_robot_description(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    generate_artifacts(graph, tmp_path)
    xml_path = tmp_path / "robot.urdf.xacro"
    tree = ET.parse(xml_path)
    root = tree.getroot()
    assert root.tag == "robot"
    assert root.attrib["name"] == "diff_drive_bot"
    links = {element.attrib["name"]: element for element in root.findall("link")}
    expected_links = {
        "base_link",
        "lidar_front",
        "camera_front",
        "imu_base",
        "wheel_left",
        "wheel_right",
    }
    assert expected_links <= set(links)
    base_mass = links["base_link"].find("inertial/mass")
    assert base_mass is not None
    assert float(base_mass.attrib["value"]) == pytest.approx(5.0)
    box = links["base_link"].find("visual/geometry/box")
    assert box is not None
    assert [float(part) for part in box.attrib["size"].split()] == pytest.approx([0.4, 0.3, 0.12])
    lidar_cyl = links["lidar_front"].find("visual/geometry/cylinder")
    assert lidar_cyl is not None
    assert float(lidar_cyl.attrib["radius"]) == pytest.approx(0.035)

    joints = {element.attrib["name"]: element for element in root.findall("joint")}
    assert joints["wheel_left_joint"].attrib["type"] == "continuous"
    assert joints["lidar_front_joint"].attrib["type"] == "fixed"
    parent = joints["lidar_front_joint"].find("parent")
    child = joints["lidar_front_joint"].find("child")
    assert parent is not None and parent.attrib["link"] == "base_link"
    assert child is not None and child.attrib["link"] == "lidar_front"
    origin = joints["lidar_front_joint"].find("origin")
    assert origin is not None
    xyz = [float(part) for part in origin.attrib["xyz"].split()]
    assert xyz == pytest.approx([0.16, 0.0, 0.12])
    axis = joints["wheel_left_joint"].find("axis")
    assert axis is not None
    assert [float(part) for part in axis.attrib["xyz"].split()] == pytest.approx([0.0, 0.0, 1.0])

    controls = root.findall("ros2_control")
    assert {xml.attrib["name"] for xml in controls} == {"wheel_left", "wheel_right"}
    control_joints = {
        joint.attrib["name"]
        for control in controls
        for joint in control.findall("joint")
    }
    assert control_joints == {"wheel_left_joint", "wheel_right_joint"}
    assert control_joints <= set(joints)
    plugin = controls[0].find("hardware/plugin")
    assert plugin is not None and plugin.text == "mock_components/GenericSystem"
    assert controls[0].find("joint/command_interface").attrib["name"] == "velocity"  # type: ignore[union-attr]


def test_launch_file_is_valid_python_with_remappings(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    generate_artifacts(graph, tmp_path)
    launch_path = tmp_path / "robot.launch.py"
    text = launch_path.read_text()
    ast.parse(text)
    compile(text, str(launch_path), "exec")
    assert "generate_launch_description" in text
    assert "/sensors/lidar_front/scan" in text
    assert "('scan', '/sensors/lidar_front/scan')" in text or (
        '("scan", "/sensors/lidar_front/scan")' in text
    )
    assert "robot_state_publisher" in text
    assert "ros2_control_node" in text
    control_section = text.split('executable="ros2_control_node"', 1)[1].split("),", 1)[0]
    assert "robot_description" in control_section
    assert "controllers.yaml" in control_section
    assert "diff_drive_controller" in text
    assert "controller_manager" in text
    assert '"--param-file"' in text
    assert '"--controller-ros-args"' in text
    assert "-r ~/cmd_vel:=/cmd_vel" in text
    assert "-r ~/odom:=/odom" in text
    # The spawner manifest node is replaced by explicit controller spawner actions.
    assert "executable='spawner'" not in text


def test_generation_is_deterministic(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    first = generate_artifacts(graph, tmp_path / "one")
    second = generate_artifacts(graph, tmp_path / "two")
    first_rel = sorted(str(path.relative_to(first.output_dir)) for path in first.files)
    second_rel = sorted(str(path.relative_to(second.output_dir)) for path in second.files)
    assert first_rel == second_rel
    for relative in first_rel:
        assert (first.output_dir / relative).read_text() == (
            second.output_dir / relative
        ).read_text()


def test_render_helpers_return_strings() -> None:
    graph = resolve_dot(EXAMPLE)
    assert "<robot" in render_urdf(graph)
    assert "diff_drive_controller" in render_controllers_yaml(graph)
    assert "def generate_launch_description" in render_launch_py(graph)


def test_cli_build_and_render(tmp_path: Path) -> None:
    runner = CliRunner()
    out_dir = tmp_path / "artifacts"
    result = runner.invoke(app, ["build", str(EXAMPLE), "--out", str(out_dir)])
    assert result.exit_code == 0, result.output
    assert "Built diff_drive_bot" in result.output
    assert (out_dir / "robot_manifest.json").is_file()
    assert (out_dir / "robot.launch.py").is_file()

    svg = tmp_path / "robot.svg"
    rendered = runner.invoke(app, ["render", str(EXAMPLE), "--out", str(svg)])
    assert rendered.exit_code == 0, rendered.output
    assert "<svg" in svg.read_text()

    invalid = tmp_path / "invalid.dot"
    invalid.write_text('digraph broken { a [kind="link", xyz="1,2"]; }', encoding="utf-8")
    failed = runner.invoke(app, ["build", str(invalid), "--out", str(tmp_path / "bad")])
    assert failed.exit_code == 1
    assert "invalid_spatial" in failed.output
