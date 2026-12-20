from __future__ import annotations

import ast
import os
import shlex
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from typer.testing import CliRunner

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.cli import app
from graph2ros.generator import generate_artifacts

REPO = Path(__file__).resolve().parents[1]
DIFFBOT = REPO / "examples" / "ros2_control_diffbot" / "robot.dot"
TB3_DIR = REPO / "examples" / "turtlebot3_waffle_pi"
UR5E_DIR = REPO / "examples" / "ur5e"
COLCON_WS = Path("/tmp/graph2ros_colcon_ws")


def _graph(dot_path: Path, catalog_path: Path | None = None):
    return resolve_dot(dot_path, load_catalog(catalog_path))


@pytest.mark.parametrize(
    "bad_name",
    ["BadName", "1robot", "my-pkg", "my__pkg", "", "has space"],
)
def test_invalid_ros_package_name_fails_loudly(
    tmp_path: Path, bad_name: str
) -> None:
    runner = CliRunner()
    result = runner.invoke(
        app,
        ["build", str(DIFFBOT), "--out", str(tmp_path / "pkg"), "--ros-pkg", bad_name],
    )
    assert result.exit_code != 0
    assert "Invalid ROS 2 package name" in result.output


def test_ros_pkg_layout_and_manifest(tmp_path: Path) -> None:
    graph = _graph(DIFFBOT)
    result = generate_artifacts(graph, tmp_path / "pkg", ros_pkg="diffbot_bringup")
    relative = {str(path.relative_to(result.output_dir)) for path in result.files}
    expected = {
        "package.xml",
        "CMakeLists.txt",
        "urdf/robot.urdf.xacro",
        "config/robot_manifest.json",
        "config/controllers.yaml",
        "config/params/teleop.yaml",
        "config/params/diffbot_base_controller.yaml",
        "launch/robot.launch.py",
        "rviz/robot.rviz",
    }
    assert expected <= relative
    assert result.manifest_path == result.output_dir / "config" / "robot_manifest.json"
    assert result.manifest_path.is_file()


def test_package_xml_has_rep144_inferred_dependencies(tmp_path: Path) -> None:
    graph = _graph(DIFFBOT)
    result = generate_artifacts(graph, tmp_path / "pkg", ros_pkg="diffbot_bringup")
    root = ET.parse(result.output_dir / "package.xml").getroot()
    assert root.tag == "package"
    assert root.attrib["format"] == "3"
    assert root.findtext("name") == "diffbot_bringup"
    assert root.findtext("license") == "Apache-2.0"
    assert root.findtext("buildtool_depend") == "ament_cmake"
    deps = {element.text for element in root.findall("exec_depend")}
    assert {
        "robot_state_publisher",
        "xacro",
        "rviz2",
        "controller_manager",
        "ros2_control",
        "ros2_controllers",
        "teleop_twist_keyboard",
    } <= deps

    tb3 = generate_artifacts(
        _graph(TB3_DIR / "robot.dot", TB3_DIR / "catalog.yaml"),
        tmp_path / "tb3",
        ros_pkg="tb3_bringup",
    )
    tb3_root = ET.parse(tb3.output_dir / "package.xml").getroot()
    tb3_deps = {element.text for element in tb3_root.findall("exec_depend")}
    assert {
        "robot_state_publisher",
        "xacro",
        "rviz2",
        "slam_toolbox",
        "nav2_controller",
        "turtlebot3_node",
        "camera_ros",
        "image_view",
    } <= tb3_deps


def test_cmakelists_installs_all_asset_directories(tmp_path: Path) -> None:
    graph = _graph(DIFFBOT)
    result = generate_artifacts(graph, tmp_path / "pkg", ros_pkg="diffbot_bringup")
    text = (result.output_dir / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "find_package(ament_cmake REQUIRED)" in text
    assert "ament_package()" in text
    for directory in ("urdf", "config", "launch", "rviz"):
        assert f"install(DIRECTORY {directory}" in text
    assert "share/${PROJECT_NAME}" in text


def test_package_launch_uses_find_package_share(tmp_path: Path) -> None:
    graph = _graph(UR5E_DIR / "robot.dot", UR5E_DIR / "catalog.yaml")
    result = generate_artifacts(graph, tmp_path / "pkg", ros_pkg="ur5e_bringup")
    launch_path = result.output_dir / "launch" / "robot.launch.py"
    text = launch_path.read_text(encoding="utf-8")
    ast.parse(text)
    compile(text, str(launch_path), "exec")
    assert "FindPackageShare" in text
    assert "'ur5e_bringup'" in text
    assert "PathJoinSubstitution" in text
    assert "urdf" in text and "config" in text and "rviz" in text
    assert "use_rviz" in text
    assert "robot.rviz" in text
    assert "# Optional RViz2 using rviz/robot.rviz" in text
    assert "launch_dir" not in text


def test_flat_build_output_remains_unchanged(tmp_path: Path) -> None:
    graph = _graph(DIFFBOT)
    result = generate_artifacts(graph, tmp_path / "flat")
    relative = {str(path.relative_to(result.output_dir)) for path in result.files}
    assert "package.xml" not in relative
    assert "CMakeLists.txt" not in relative
    assert "robot.urdf.xacro" in relative
    assert "controllers.yaml" in relative
    assert "launch/robot.launch.py" not in relative
    assert "robot.launch.py" in relative
    assert "robot.rviz" in relative


def _colcon_command(package_name: str, workspace: Path) -> tuple[list[str], str]:
    colcon = shutil.which("colcon")
    assert colcon is not None
    args = [
        "--log-base",
        str(workspace / "log"),
        "build",
        "--base-paths",
        str(workspace / "src"),
        "--packages-select",
        package_name,
        "--build-base",
        str(workspace / "build"),
        "--install-base",
        str(workspace / "install"),
    ]
    python_candidates = [
        os.environ.get("ROS_PYTHON_EXECUTABLE", ""),
        "/usr/bin/python3",
        shutil.which("python3") or "",
    ]
    for candidate in python_candidates:
        if not candidate or not Path(candidate).is_file():
            continue
        check = subprocess.run(
            [candidate, "-c", "import catkin_pkg"],
            capture_output=True,
            text=True,
            check=False,
        )
        if check.returncode == 0:
            args.extend(
                [
                    "--cmake-args",
                    f"-DPython3_EXECUTABLE={candidate}",
                ]
            )
            break
    if os.environ.get("AMENT_PREFIX_PATH"):
        return [colcon, *args], "ament_cmake"
    setup_scripts = sorted(Path("/opt/ros").glob("*/setup.bash"))
    if setup_scripts:
        setup = shlex.quote(str(setup_scripts[-1]))
        colcon_arg = " ".join(shlex.quote(part) for part in [colcon, *args])
        return (
            [
                shutil.which("bash") or "bash",
                "-c",
                f"source {setup} && exec {colcon_arg}",
            ],
            "ament_cmake",
        )
    return [colcon, *args], "ament_cmake"


@pytest.mark.skipif(shutil.which("colcon") is None, reason="colcon is not installed")
def test_colcon_build_smoke() -> None:
    graph = _graph(DIFFBOT)
    package_name = "diffbot_bringup"
    shutil.rmtree(COLCON_WS, ignore_errors=True)
    try:
        generated = generate_artifacts(
            graph, COLCON_WS / "src" / package_name, ros_pkg=package_name
        )
        assert (generated.output_dir / "package.xml").is_file()
        command, _ = _colcon_command(package_name, COLCON_WS)
        completed = subprocess.run(
            command,
            cwd=COLCON_WS,
            capture_output=True,
            text=True,
            timeout=180,
            check=False,
        )
        assert completed.returncode == 0, completed.stdout + completed.stderr
        share = COLCON_WS / "install" / package_name / "share" / package_name
        assert (share / "package.xml").is_file()
        assert (share / "urdf" / "robot.urdf.xacro").is_file()
        assert (share / "config" / "controllers.yaml").is_file()
        assert (share / "launch" / "robot.launch.py").is_file()
        assert (share / "rviz" / "robot.rviz").is_file()
    finally:
        shutil.rmtree(COLCON_WS, ignore_errors=True)
    assert not COLCON_WS.exists()
