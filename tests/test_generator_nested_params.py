from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.generator import generate_artifacts, render_controllers_yaml

REPO = Path(__file__).resolve().parents[1]


def _example(name: str) -> tuple[Path, Path | None]:
    directory = REPO / "examples" / name
    catalog = directory / "catalog.yaml"
    return directory / "robot.dot", catalog if catalog.is_file() else None


def test_dotted_controller_params_emit_nested_yaml(tmp_path: Path) -> None:
    dot_path, catalog_path = _example("ros2_control_diffbot")
    graph = resolve_dot(dot_path, load_catalog(catalog_path))
    result = generate_artifacts(graph, tmp_path / "build")

    payload = yaml.safe_load((result.output_dir / "controllers.yaml").read_text())
    params = payload["diffbot_base_controller"]["ros__parameters"]
    assert "linear.x.max_velocity" not in params
    assert "angular.z.max_velocity" not in params
    assert params["linear"]["x"]["max_velocity"] == pytest.approx(1.0)
    assert params["linear"]["x"]["min_velocity"] == pytest.approx(-1.0)
    assert params["linear"]["x"]["max_acceleration"] == pytest.approx(1.0)
    assert params["angular"]["z"]["max_velocity"] == pytest.approx(1.0)
    assert params["angular"]["z"]["min_acceleration"] == pytest.approx(-1.0)

    node_payload = yaml.safe_load(
        (result.output_dir / "params" / "diffbot_base_controller.yaml").read_text()
    )
    node_params = node_payload["diffbot_base_controller"]["ros__parameters"]
    assert node_params["linear"]["x"]["max_velocity"] == pytest.approx(1.0)
    assert "linear.x.max_velocity" not in node_params


def test_dotted_node_params_emit_nested_yaml(tmp_path: Path) -> None:
    dot_path = tmp_path / "nested_node.dot"
    dot_path.write_text(
        """
        digraph nested_node {
          node1 [
            kind="ros_node",
            pkg="demo_pkg",
            exec="demo_node",
            "filter.alpha"="0.5",
            "filter.beta.gamma"="2"
          ];
        }
        """,
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path)
    result = generate_artifacts(graph, tmp_path / "build")
    payload = yaml.safe_load(
        (result.output_dir / "params" / "node1.yaml").read_text(encoding="utf-8")
    )
    params = payload["node1"]["ros__parameters"]
    assert "filter.alpha" not in params
    assert params["filter"]["alpha"] == pytest.approx(0.5)
    assert params["filter"]["beta"]["gamma"] == 2


def test_generated_urdf_and_controller_schema_per_example(tmp_path: Path) -> None:
    # --- ros2_control DiffBot -------------------------------------------------
    dot_path, catalog_path = _example("ros2_control_diffbot")
    graph = resolve_dot(dot_path, load_catalog(catalog_path))
    result = generate_artifacts(graph, tmp_path / "diffbot")
    root = ET.parse(result.output_dir / "robot.urdf.xacro").getroot()
    links = {link.attrib["name"] for link in root.findall("link")}
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    assert links == {
        "base_link",
        "left_wheel",
        "right_wheel",
        "caster_frontal_wheel",
        "caster_rear_wheel",
    }
    assert set(joints) == {
        "left_wheel_joint",
        "right_wheel_joint",
        "caster_frontal_wheel_joint",
        "caster_rear_wheel_joint",
    }
    assert joints["left_wheel_joint"].attrib["type"] == "continuous"
    assert joints["caster_frontal_wheel_joint"].attrib["type"] == "fixed"
    controls = root.findall("ros2_control")
    assert {block.attrib["name"] for block in controls} == {"left_wheel", "right_wheel"}
    for block in controls:
        assert [i.attrib["name"] for i in block.findall("joint/command_interface")] == [
            "velocity"
        ]
        assert [i.attrib["name"] for i in block.findall("joint/state_interface")] == [
            "position",
            "velocity",
        ]
    assert {
        joint.attrib["name"]
        for block in controls
        for joint in block.findall("joint")
    } <= set(joints)
    controllers = yaml.safe_load(
        (result.output_dir / "controllers.yaml").read_text(encoding="utf-8")
    )
    drive = controllers["diffbot_base_controller"]["ros__parameters"]
    assert drive["use_stamped_vel"] is True
    assert drive["enable_odom_tf"] is True

    # --- TurtleBot3 Waffle Pi -------------------------------------------------
    dot_path, catalog_path = _example("turtlebot3_waffle_pi")
    graph = resolve_dot(dot_path, load_catalog(catalog_path))
    result = generate_artifacts(graph, tmp_path / "tb3")
    root = ET.parse(result.output_dir / "robot.urdf.xacro").getroot()
    links = {link.attrib["name"] for link in root.findall("link")}
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    assert len(links) == 11
    assert len(joints) == 10
    assert joints["wheel_left_joint"].attrib["type"] == "continuous"
    assert joints["wheel_right_joint"].attrib["type"] == "continuous"
    assert joints["camera_rgb_optical_joint"].attrib["type"] == "fixed"
    assert root.findall("ros2_control") == []
    tb3_controllers = yaml.safe_load(
        (result.output_dir / "controllers.yaml").read_text(encoding="utf-8")
    )
    manager = tb3_controllers["controller_manager"]["ros__parameters"]
    assert set(manager) == {"update_rate"}

    # --- UR5e ----------------------------------------------------------------
    dot_path, catalog_path = _example("ur5e")
    graph = resolve_dot(dot_path, load_catalog(catalog_path))
    result = generate_artifacts(graph, tmp_path / "ur5e")
    root = ET.parse(result.output_dir / "robot.urdf.xacro").getroot()
    links = {link.attrib["name"] for link in root.findall("link")}
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    assert links == {
        "world",
        "base_link",
        "base_link_inertia",
        "shoulder_link",
        "upper_arm_link",
        "forearm_link",
        "wrist_1_link",
        "wrist_2_link",
        "wrist_3_link",
        "ft_frame",
        "base",
        "flange",
        "tool0",
    }
    arm_joint_names = {
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    }
    assert arm_joint_names <= set(joints)
    assert all(joints[name].attrib["type"] == "revolute" for name in arm_joint_names)
    controls = root.findall("ros2_control")
    assert len(controls) == 6
    for block in controls:
        assert [i.attrib["name"] for i in block.findall("joint/command_interface")] == [
            "position",
        ]
        assert [i.attrib["name"] for i in block.findall("joint/state_interface")] == [
            "position",
            "velocity",
        ]
    assert {joint.attrib["name"] for block in controls for joint in block.findall("joint")} == (
        arm_joint_names
    )
    ur_controllers = yaml.safe_load(
        (result.output_dir / "controllers.yaml").read_text(encoding="utf-8")
    )
    arm = ur_controllers["arm_controller"]["ros__parameters"]
    assert arm["joints"] == [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    assert arm["command_interfaces"] == ["position"]
    assert arm["state_interfaces"] == ["position", "velocity"]

    # --- diff_drive -----------------------------------------------------------
    dot_path, catalog_path = _example("diff_drive")
    graph = resolve_dot(dot_path, load_catalog(catalog_path))
    result = generate_artifacts(graph, tmp_path / "diff_drive")
    root = ET.parse(result.output_dir / "robot.urdf.xacro").getroot()
    links = {link.attrib["name"] for link in root.findall("link")}
    joints = {joint.attrib["name"] for joint in root.findall("joint")}
    assert links == {
        "base_link",
        "lidar_front",
        "camera_front",
        "imu_base",
        "wheel_left",
        "wheel_right",
    }
    assert joints == {
        "lidar_front_joint",
        "camera_front_joint",
        "imu_base_joint",
        "wheel_left_joint",
        "wheel_right_joint",
    }
    controls = root.findall("ros2_control")
    assert {block.attrib["name"] for block in controls} == {"wheel_left", "wheel_right"}
    diff_drive_controllers = yaml.safe_load(
        (result.output_dir / "controllers.yaml").read_text(encoding="utf-8")
    )
    drive = diff_drive_controllers["diff_drive_controller"]["ros__parameters"]
    assert drive["use_stamped_vel"] is True
    assert drive["enable_odom_tf"] is False
    assert drive["left_wheel_names"] == ["wheel_left_joint"]
    assert drive["right_wheel_names"] == ["wheel_right_joint"]


def test_joint_trajectory_controller_accepts_explicit_interface_override() -> None:
    dot_path, catalog_path = _example("ur5e")
    graph = resolve_dot(dot_path, load_catalog(catalog_path))
    controller = graph.node_map["arm_controller"]
    controller.params["command_interfaces"] = ["position", "velocity"]
    controller.params["state_interfaces"] = ["position", "velocity"]
    payload = yaml.safe_load(render_controllers_yaml(graph))
    params = payload["arm_controller"]["ros__parameters"]
    assert params["command_interfaces"] == ["position", "velocity"]
    assert params["state_interfaces"] == ["position", "velocity"]
