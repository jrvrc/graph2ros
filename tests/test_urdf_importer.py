from __future__ import annotations

import math
import os
import shlex
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import pytest
from typer.testing import CliRunner

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.cli import app
from graph2ros.dot_loader import render_svg
from graph2ros.generator import generate_artifacts
from graph2ros.urdf_importer import import_urdf
from graph2ros.validator import validate_graph

REPO = Path(__file__).resolve().parents[1]
EXAMPLES = {
    "ros2_control_diffbot": REPO / "examples" / "ros2_control_diffbot",
    "turtlebot3_waffle_pi": REPO / "examples" / "turtlebot3_waffle_pi",
    "ur5e": REPO / "examples" / "ur5e",
}


def _xacro_env() -> dict[str, str] | None:
    if shutil.which("xacro") is not None:
        return dict(os.environ)
    setup_scripts = sorted(Path("/opt/ros").glob("*/setup.bash"))
    if not setup_scripts:
        return None
    setup = shlex.quote(str(setup_scripts[-1]))
    completed = subprocess.run(
        ["bash", "-c", f"source {setup} && env -0"],
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        return None
    env: dict[str, str] = {}
    for entry in completed.stdout.decode("utf-8", errors="replace").split("\0"):
        if "=" in entry:
            key, value = entry.split("=", 1)
            env[key] = value
    if shutil.which("xacro", path=env.get("PATH")) is None:
        return None
    return env


def _parse_vector(raw: str | None, default: tuple[float, float, float]) -> tuple[float, ...]:
    if raw is None or not raw.strip():
        return default
    values = tuple(float(part) for part in raw.replace(",", " ").split())
    assert len(values) == 3
    return values


def _approx_optional(
    left: float | None, right: float | None, *, label: str
) -> None:
    if left is None or right is None:
        assert left is None and right is None, f"{label}: {left!r} != {right!r}"
        return
    assert math.isclose(left, right, abs_tol=1e-6, rel_tol=0.0), (
        f"{label}: {left!r} != {right!r}"
    )


def _extract_joints(root: ET.Element) -> dict[str, dict[str, Any]]:
    joints: dict[str, dict[str, Any]] = {}
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        xyz = _parse_vector(
            origin.attrib.get("xyz") if origin is not None else None,
            (0.0, 0.0, 0.0),
        )
        rpy = _parse_vector(
            origin.attrib.get("rpy") if origin is not None else None,
            (0.0, 0.0, 0.0),
        )
        axis_element = joint.find("axis")
        axis = _parse_vector(
            axis_element.attrib.get("xyz") if axis_element is not None else None,
            (1.0, 0.0, 0.0),
        )
        limit = joint.find("limit")
        dynamics = joint.find("dynamics")

        def opt_attr(element: ET.Element | None, attr: str) -> float | None:
            if element is None or element.attrib.get(attr) is None:
                return None
            return float(element.attrib[attr])

        parent = joint.find("parent")
        child = joint.find("child")
        assert parent is not None and child is not None
        joints[joint.attrib["name"]] = {
            "type": joint.attrib["type"],
            "parent": parent.attrib["link"],
            "child": child.attrib["link"],
            "xyz": xyz,
            "rpy": rpy,
            "axis": axis,
            "lower": opt_attr(limit, "lower"),
            "upper": opt_attr(limit, "upper"),
            "effort": opt_attr(limit, "effort"),
            "velocity": opt_attr(limit, "velocity"),
            "damping": opt_attr(dynamics, "damping"),
            "friction": opt_attr(dynamics, "friction"),
        }
    return joints


def _extract_links(root: ET.Element) -> dict[str, dict[str, Any]]:
    links: dict[str, dict[str, Any]] = {}
    for link in root.findall("link"):
        mass_element = link.find("inertial/mass")
        mass = (
            float(mass_element.attrib["value"])
            if mass_element is not None
            else None
        )
        geometry: tuple[str, tuple[float, ...]] | None = None
        for container_tag in ("visual", "collision"):
            for container in link.findall(container_tag):
                geom = container.find("geometry")
                if geom is None or len(geom) == 0:
                    continue
                shape = geom[0]
                if shape.tag == "box":
                    geometry = (
                        "box",
                        _parse_vector(shape.attrib.get("size"), (0.0, 0.0, 0.0)),
                    )
                elif shape.tag == "cylinder":
                    geometry = (
                        "cylinder",
                        (
                            float(shape.attrib["radius"]),
                            float(shape.attrib["length"]),
                        ),
                    )
                elif shape.tag == "sphere":
                    geometry = ("sphere", (float(shape.attrib["radius"]),))
                else:
                    geometry = (shape.tag, ())
                break
            if geometry is not None:
                break
        links[link.attrib["name"]] = {"mass": mass, "geometry": geometry}
    return links


def _assert_parity(original: ET.Element, rebuilt: ET.Element) -> None:
    original_links = _extract_links(original)
    rebuilt_links = _extract_links(rebuilt)
    assert set(original_links) == set(rebuilt_links)
    for name, original_link in original_links.items():
        rebuilt_link = rebuilt_links[name]
        _approx_optional(
            original_link["mass"],
            rebuilt_link["mass"],
            label=f"link {name} mass",
        )
        assert original_link["geometry"] == rebuilt_link["geometry"], (
            f"link {name} geometry mismatch"
        )

    original_joints = _extract_joints(original)
    rebuilt_joints = _extract_joints(rebuilt)
    assert set(original_joints) == set(rebuilt_joints)
    for name, original_joint in original_joints.items():
        rebuilt_joint = rebuilt_joints[name]
        assert original_joint["type"] == rebuilt_joint["type"], name
        assert original_joint["parent"] == rebuilt_joint["parent"], name
        assert original_joint["child"] == rebuilt_joint["child"], name
        for vector_key in ("xyz", "rpy", "axis"):
            for left, right in zip(
                original_joint[vector_key], rebuilt_joint[vector_key], strict=True
            ):
                assert math.isclose(left, right, abs_tol=1e-6, rel_tol=0.0), (
                    f"joint {name} {vector_key}: {left} != {right}"
                )
        for scalar_key in (
            "lower",
            "upper",
            "effort",
            "velocity",
            "damping",
            "friction",
        ):
            _approx_optional(
                original_joint[scalar_key],
                rebuilt_joint[scalar_key],
                label=f"joint {name} {scalar_key}",
            )


@pytest.mark.parametrize(
    ("example_name", "expected_rankdir"),
    [
        ("ros2_control_diffbot", "LR"),
        ("turtlebot3_waffle_pi", "LR"),
        ("ur5e", "TB"),
    ],
)
def test_import_urdf_round_trip(
    example_name: str, expected_rankdir: str, tmp_path: Path
) -> None:
    env = _xacro_env()
    if env is None:
        pytest.skip("xacro via installed ROS 2 environment is unavailable")
    example_dir = EXAMPLES[example_name]
    catalog_path = example_dir / "catalog.yaml"
    catalog = load_catalog(catalog_path if catalog_path.is_file() else None)
    graph = resolve_dot(example_dir / "robot.dot", catalog)

    build = generate_artifacts(graph, tmp_path / "build")
    expanded = subprocess.run(
        ["xacro", str(build.output_dir / "robot.urdf.xacro")],
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert expanded.returncode == 0, expanded.stderr
    original_urdf = tmp_path / "original.urdf"
    original_urdf.write_text(expanded.stdout, encoding="utf-8")

    imported_dot = tmp_path / "imported.dot"
    result = import_urdf(original_urdf, imported_dot)
    assert result.used_xacro is False
    assert result.link_count == sum(1 for node in graph.nodes if node.is_physical)
    assert result.rankdir == expected_rankdir
    dot_text = imported_dot.read_text(encoding="utf-8")
    assert f"rankdir={expected_rankdir}" in dot_text
    assert 'bgcolor="white"' in dot_text
    assert "subgraph cluster_" in dot_text
    assert 'kind="kinematic"' in dot_text
    assert "arrowhead=none" in dot_text
    if example_name == "ur5e":
        assert "Arm-like chain" in dot_text
    assert not any(
        line.lstrip().startswith("#") for line in dot_text.splitlines()
    )

    imported_graph = resolve_dot(imported_dot)
    report = validate_graph(imported_graph)
    assert report.valid, report.format()
    assert not report.warnings, report.format()

    rebuilt_build = generate_artifacts(imported_graph, tmp_path / "rebuilt")
    reexpanded = subprocess.run(
        ["xacro", str(rebuilt_build.output_dir / "robot.urdf.xacro")],
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert reexpanded.returncode == 0, reexpanded.stderr
    rebuilt_urdf = tmp_path / "rebuilt.urdf"
    rebuilt_urdf.write_text(reexpanded.stdout, encoding="utf-8")

    _assert_parity(
        ET.parse(original_urdf).getroot(),
        ET.parse(rebuilt_urdf).getroot(),
    )

    svg_path = render_svg(imported_dot, tmp_path / "imported.svg")
    assert "<svg" in svg_path.read_text(encoding="utf-8")


def test_mesh_geometry_is_preserved_without_crashing(tmp_path: Path) -> None:
    urdf_path = tmp_path / "mesh_bot.urdf"
    urdf_path.write_text(
        """<?xml version="1.0"?>
<robot name="mesh-bot">
  <link name="base_link">
    <inertial><mass value="1.5"/></inertial>
    <visual>
      <geometry><mesh filename="package://demo/meshes/base.stl"/></geometry>
    </visual>
  </link>
  <link name="tool">
    <visual>
      <geometry><box size="0.02 0.03 0.04"/></geometry>
    </visual>
  </link>
  <joint name="base_tool_joint" type="fixed">
    <parent link="base_link"/>
    <child link="tool"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )
    out = tmp_path / "mesh.dot"
    result = import_urdf(urdf_path, out)
    assert result.robot_name == "mesh_bot"
    dot_text = out.read_text(encoding="utf-8")
    assert 'mesh="package://demo/meshes/base.stl"' in dot_text
    assert 'geometry="none"' in dot_text

    graph = resolve_dot(out)
    report = validate_graph(graph)
    assert report.valid, report.format()
    base = graph.node_map["base_link"]
    assert base.props["mesh"] == "package://demo/meshes/base.stl"
    assert base.urdf is not None and base.urdf.geometry == "none"
    assert base.mass == 1.5

    built = generate_artifacts(graph, tmp_path / "build")
    ET.parse(built.output_dir / "robot.urdf.xacro")
    assert built.output_dir.joinpath("robot.rviz").is_file()


def test_cli_import_xacro_and_xacro_failure(tmp_path: Path) -> None:
    env = _xacro_env()
    cli = Path(sys.executable).with_name("graph2ros")
    assert cli.is_file()

    xacro_path = tmp_path / "tiny.urdf.xacro"
    xacro_path.write_text(
        """<?xml version="1.0"?>
<robot name="tiny-bot" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:property name="offset" value="0.25"/>
  <link name="base_link"/>
  <link name="sensor_link"/>
  <joint name="sensor_joint" type="fixed">
    <parent link="base_link"/>
    <child link="sensor_link"/>
    <origin xyz="0 0 ${offset}" rpy="0 0 0"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )
    out = tmp_path / "tiny.dot"
    if env is not None:
        completed = subprocess.run(
            [str(cli), "import-urdf", str(xacro_path), "--out", str(out)],
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
            check=False,
        )
        assert completed.returncode == 0, completed.stdout + completed.stderr
        assert out.is_file()
        assert "Imported tiny_bot" in completed.stdout
        assert 'xyz="0.0,0.0,0.25"' in out.read_text(encoding="utf-8")

        broken = tmp_path / "broken.urdf.xacro"
        broken.write_text("<robot name='broken'><link name='a'>", encoding="utf-8")
        failed = subprocess.run(
            [
                str(cli),
                "import-urdf",
                str(broken),
                "--out",
                str(tmp_path / "broken.dot"),
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
            check=False,
        )
        assert failed.returncode != 0
        combined = failed.stdout + failed.stderr
        assert "xacro failed" in combined
        assert "broken.urdf.xacro" in combined
    else:
        pytest.skip("xacro via installed ROS 2 environment is unavailable")

    missing = subprocess.run(
        [str(cli), "import-urdf", str(xacro_path), "--out", str(out)],
        env={**os.environ, "PATH": str(tmp_path / "empty")},
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert missing.returncode != 0
    assert "xacro" in (missing.stdout + missing.stderr)


def test_cli_name_rankdir_and_invalid_rankdir(tmp_path: Path) -> None:
    urdf_path = tmp_path / "demo.urdf"
    urdf_path.write_text(
        """<?xml version="1.0"?>
<robot name="demo-robot">
  <link name="base_link"/>
  <link name="child_link"/>
  <joint name="child_joint" type="fixed">
    <parent link="base_link"/>
    <child link="child_link"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )
    runner = CliRunner()
    out = tmp_path / "demo.dot"
    result = runner.invoke(
        app,
        [
            "import-urdf",
            str(urdf_path),
            "--out",
            str(out),
            "--name",
            "my robot 2",
            "--rankdir",
            "TB",
        ],
    )
    assert result.exit_code == 0, result.output
    text = out.read_text(encoding="utf-8")
    assert "digraph my_robot_2 {" in text
    assert "rankdir=TB" in text

    invalid = runner.invoke(
        app,
        [
            "import-urdf",
            str(urdf_path),
            "--out",
            str(tmp_path / "bad.dot"),
            "--rankdir",
            "RL",
        ],
    )
    assert invalid.exit_code != 0
    assert "Invalid rankdir" in invalid.output

    missing_xacro = runner.invoke(
        app,
        [
            "import-urdf",
            str(tmp_path / "fake.urdf.xacro"),
            "--out",
            str(tmp_path / "fake.dot"),
        ],
    )
    assert missing_xacro.exit_code != 0
    assert "not found" in missing_xacro.output


def test_imported_clusters_follow_heuristics(tmp_path: Path) -> None:
    env = _xacro_env()
    if env is None:
        pytest.skip("xacro via installed ROS 2 environment is unavailable")
    example_dir = EXAMPLES["turtlebot3_waffle_pi"]
    graph = resolve_dot(
        example_dir / "robot.dot", load_catalog(example_dir / "catalog.yaml")
    )
    build = generate_artifacts(graph, tmp_path / "build")
    expanded = subprocess.run(
        ["xacro", str(build.output_dir / "robot.urdf.xacro")],
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert expanded.returncode == 0, expanded.stderr
    original = tmp_path / "tb3.urdf"
    original.write_text(expanded.stdout, encoding="utf-8")
    out = tmp_path / "tb3.dot"
    import_urdf(original, out)
    imported = resolve_dot(out)
    assert imported.node_map["base_footprint"].group == "cluster_body"
    assert imported.node_map["base_scan"].group == "cluster_sensors"
    assert imported.node_map["imu_link"].group == "cluster_sensors"
    assert imported.node_map["camera_link"].group == "cluster_sensors"

    diffbot_dir = EXAMPLES["ros2_control_diffbot"]
    diffbot_graph = resolve_dot(diffbot_dir / "robot.dot")
    diffbot_build = generate_artifacts(diffbot_graph, tmp_path / "diffbot")
    expanded = subprocess.run(
        ["xacro", str(diffbot_build.output_dir / "robot.urdf.xacro")],
        env=env,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert expanded.returncode == 0, expanded.stderr
    diffbot_urdf = tmp_path / "diffbot.urdf"
    diffbot_urdf.write_text(expanded.stdout, encoding="utf-8")
    diffbot_dot = tmp_path / "diffbot.dot"
    import_urdf(diffbot_urdf, diffbot_dot)
    diffbot_imported = resolve_dot(diffbot_dot)
    assert diffbot_imported.node_map["left_wheel"].kind == "motor"
    assert diffbot_imported.node_map["left_wheel"].group == "cluster_actuators"
    assert diffbot_imported.node_map["base_link"].group == "cluster_body"
