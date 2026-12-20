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
    assert len(loaded.edges) == 13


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
    ctrl = desired.node_map["diff_drive_ctrl"]
    ctrl.params.pop("use_stamped_vel", None)
    ctrl.props.pop("use_stamped_vel", None)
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
    # Interactive teleop nodes are gated on a TTY unless explicitly forced.
    assert graph.node_map["teleop"].interactive is True
    assert "enable_interactive_nodes" in text
    assert "sys.stdin.isatty()" in text
    assert 'condition=IfCondition(LaunchConfiguration("enable_interactive_nodes"))' in text
    assert "condition=IfCondition" in text
    teleop_yaml = yaml.safe_load((tmp_path / "params" / "teleop.yaml").read_text())
    assert teleop_yaml["teleop"]["ros__parameters"] == {}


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


def test_urdf_supports_revolute_limits_joint_names_and_empty_links(
    tmp_path: Path,
) -> None:
    dot_path = tmp_path / "arm.dot"
    dot_path.write_text(
        """
        digraph arm {
          base [kind="link", frame="base", geometry="none"];
          shoulder [
            kind="motor",
            parent="base",
            frame="shoulder",
            joint_name="shoulder_pitch_joint",
            xyz="0,0,0.2",
            axis="0,1,0",
            joint_type="revolute",
            lower="-1.25",
            upper="2.5",
            effort="42",
            velocity="3.5",
            damping="0.1",
            friction="0.05",
            geometry="sphere",
            radius="0.2",
            mass="2.0",
            command_interfaces="position,effort",
            state_interfaces="position,velocity,effort"
          ];
        }
        """,
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path)
    xml = ET.fromstring(render_urdf(graph))
    links = {link.attrib["name"]: link for link in xml.findall("link")}
    assert links["base"].find("inertial") is None
    assert links["base"].find("visual") is None
    sphere = links["shoulder"].find("visual/geometry/sphere")
    assert sphere is not None
    assert float(sphere.attrib["radius"]) == pytest.approx(0.2)

    joint = xml.find("joint")
    assert joint is not None
    assert joint.attrib["name"] == "shoulder_pitch_joint"
    assert joint.attrib["type"] == "revolute"
    limit = joint.find("limit")
    assert limit is not None
    assert float(limit.attrib["lower"]) == pytest.approx(-1.25)
    assert float(limit.attrib["upper"]) == pytest.approx(2.5)
    assert float(limit.attrib["effort"]) == pytest.approx(42.0)
    assert float(limit.attrib["velocity"]) == pytest.approx(3.5)
    dynamics = joint.find("dynamics")
    assert dynamics is not None
    assert float(dynamics.attrib["damping"]) == pytest.approx(0.1)
    assert float(dynamics.attrib["friction"]) == pytest.approx(0.05)

    control = xml.find("ros2_control")
    assert control is not None
    assert [item.attrib["name"] for item in control.findall("joint/command_interface")] == [
        "position",
        "effort",
    ]
    assert [item.attrib["name"] for item in control.findall("joint/state_interface")] == [
        "position",
        "velocity",
        "effort",
    ]


def test_joint_trajectory_controller_inferred_in_kinematic_order(tmp_path: Path) -> None:
    dot_path = tmp_path / "jtc.dot"
    dot_path.write_text(
        """
        digraph arm_ctrl_test {
          base [kind="link", frame="base"];
          wrist [
            kind="motor", parent="forearm", frame="wrist", joint_name="wrist_joint",
            axis="0,0,1", joint_type="revolute", lower="-1", upper="1",
            command_interfaces="position,velocity,effort",
            state_interfaces="position,velocity,effort"
          ];
          shoulder [
            kind="motor", parent="base", frame="shoulder", joint_name="shoulder_joint",
            axis="0,0,1", joint_type="revolute", lower="-1", upper="1",
            command_interfaces="position,velocity,effort",
            state_interfaces="position,velocity,effort"
          ];
          forearm [
            kind="motor", parent="shoulder", frame="forearm", joint_name="elbow_joint",
            axis="0,0,1", joint_type="revolute", lower="-1", upper="1",
            command_interfaces="position,velocity,effort",
            state_interfaces="position,velocity,effort"
          ];
          arm_controller [
            kind="ros_node",
            pkg="controller_manager",
            exec="spawner",
            controller_type="joint_trajectory_controller/JointTrajectoryController",
            controller_name="trajectory_controller"
          ];
          arm_controller -> shoulder [port="velocity"];
          arm_controller -> wrist [port="velocity"];
          arm_controller -> forearm [port="velocity"];
        }
        """,
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path)
    payload = yaml.safe_load(render_controllers_yaml(graph))
    manager = payload["controller_manager"]["ros__parameters"]
    assert manager["trajectory_controller"]["type"] == (
        "joint_trajectory_controller/JointTrajectoryController"
    )
    params = payload["trajectory_controller"]["ros__parameters"]
    assert params["joints"] == ["shoulder_joint", "elbow_joint", "wrist_joint"]
    assert params["command_interfaces"] == ["position"]
    assert params["state_interfaces"] == ["position", "velocity"]


def test_actuator_without_ros2control_skips_motor_control_generation(
    tmp_path: Path,
) -> None:
    catalog_path = tmp_path / "catalog.yaml"
    catalog_path.write_text(
        """
        version: 1
        kinds:
          linear_actuator:
            category: actuator
            frame: "{name}"
            urdf:
              joint_type: prismatic
              geometry: box
              size: [0.1, 0.1, 0.1]
              mass: 1.0
            inputs:
              velocity:
                interface: velocity
        """,
        encoding="utf-8",
    )
    dot_path = tmp_path / "actuator.dot"
    dot_path.write_text(
        """
        digraph actuator_test {
          base [kind="link", frame="base"];
          slider [
            kind="linear_actuator",
            parent="base",
            frame="slider",
            joint_type="prismatic",
            lower="0",
            upper="0.5",
            effort="10",
            velocity="0.2"
          ];
        }
        """,
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path, catalog_path=catalog_path)
    xml = ET.fromstring(render_urdf(graph))
    assert xml.findall("ros2_control") == []
    controllers = yaml.safe_load(render_controllers_yaml(graph))
    manager = controllers["controller_manager"]["ros__parameters"]
    assert "joint_state_broadcaster" not in manager
    launch_text = render_launch_py(graph)
    assert "ros2_control_node" not in launch_text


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
