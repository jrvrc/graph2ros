from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.generator import generate_artifacts, render_rviz

REPO = Path(__file__).resolve().parents[1]
EXAMPLE_DIRS = sorted(
    path for path in (REPO / "examples").iterdir() if (path / "robot.dot").is_file()
)


def _catalog_for(example_dir: Path) -> Path | None:
    catalog = example_dir / "catalog.yaml"
    return catalog if catalog.is_file() else None


def _graph(example_name: str):
    directory = REPO / "examples" / example_name
    catalog_path = _catalog_for(directory)
    return resolve_dot(directory / "robot.dot", load_catalog(catalog_path))


def _displays(config: dict) -> list[dict]:
    return config["Visualization Manager"]["Displays"]


def _by_class(config: dict, class_name: str) -> list[dict]:
    return [display for display in _displays(config) if display.get("Class") == class_name]


def _topic_values(config: dict) -> dict[tuple[str, str], dict]:
    result: dict[tuple[str, str], dict] = {}
    for display in _displays(config):
        topic = display.get("Topic")
        if isinstance(topic, dict) and "Value" in topic:
            result[(display["Class"], topic["Value"])] = topic
    return result


@pytest.mark.parametrize(
    "example_dir", EXAMPLE_DIRS, ids=[path.name for path in EXAMPLE_DIRS]
)
def test_rviz_generated_for_every_example_is_valid_yaml(example_dir: Path) -> None:
    catalog_path = _catalog_for(example_dir)
    graph = resolve_dot(example_dir / "robot.dot", load_catalog(catalog_path))
    config = yaml.safe_load(render_rviz(graph))
    assert isinstance(config, dict)
    displays = _displays(config)
    classes = [display["Class"] for display in displays]
    assert "rviz_default_plugins/Grid" in classes
    assert "rviz_default_plugins/RobotModel" in classes
    assert "rviz_default_plugins/TF" in classes

    robot_model = _by_class(config, "rviz_default_plugins/RobotModel")[0]
    assert robot_model["Description Source"] == "Topic"
    assert robot_model["Description Topic"]["Value"] == "/robot_description"
    assert config["Visualization Manager"]["Global Options"]["Fixed Frame"]


@pytest.mark.parametrize(
    ("example_name", "expected_fixed_frame"),
    [
        ("diff_drive", "map"),
        ("turtlebot3_waffle_pi", "map"),
        ("ros2_control_diffbot", "odom"),
        ("ur5e", "world"),
    ],
)
def test_rviz_fixed_frame_selection(example_name: str, expected_fixed_frame: str) -> None:
    config = yaml.safe_load(render_rviz(_graph(example_name)))
    assert config["Visualization Manager"]["Global Options"]["Fixed Frame"] == (
        expected_fixed_frame
    )


def test_rviz_deduplicates_topics_and_matches_qos() -> None:
    config = yaml.safe_load(render_rviz(_graph("turtlebot3_waffle_pi")))
    topics = _topic_values(config)
    scan_key = ("rviz_default_plugins/LaserScan", "/scan")
    assert scan_key in topics
    assert topics[scan_key]["Reliability Policy"] == "Best Effort"
    assert topics[scan_key]["Durability Policy"] == "Volatile"
    assert sum(1 for display in _displays(config) if display["Class"] == scan_key[0]) == 1

    map_key = ("rviz_default_plugins/Map", "/map")
    assert map_key in topics
    assert topics[map_key]["Reliability Policy"] == "Reliable"
    assert topics[map_key]["Durability Policy"] == "Transient Local"

    odom_key = ("rviz_default_plugins/Odometry", "/odom")
    odom = _by_class(config, "rviz_default_plugins/Odometry")
    assert len(odom) == 1
    assert odom[0]["Keep"] == 50
    assert odom_key in topics

    image_key = ("rviz_default_plugins/Image", "/camera/image_raw")
    assert image_key in topics
    assert topics[image_key]["Reliability Policy"] == "Best Effort"

    classes = [display["Class"] for display in _displays(config)]
    assert all("Imu" not in class_name for class_name in classes)


def test_rviz_never_emits_broken_imu_display(tmp_path: Path) -> None:
    dot_path = tmp_path / "imu_only.dot"
    dot_path.write_text(
        """
        digraph imu_only {
          base_link [kind="link", frame="base_link", geometry="none"];
          imu_link [kind="imu", parent="base_link", frame="imu_link"];
          imu_base -> imu_link [
            port="imu",
            topic="/imu",
            msg_type="sensor_msgs/msg/Imu",
            qos="sensor_data"
          ];
        }
        """,
        encoding="utf-8",
    )
    graph = resolve_dot(dot_path)
    result = generate_artifacts(graph, tmp_path / "out")
    config = yaml.safe_load((result.output_dir / "robot.rviz").read_text(encoding="utf-8"))
    classes = [display["Class"] for display in _displays(config)]
    assert not any("Imu" in class_name for class_name in classes)
    assert config["Visualization Manager"]["Global Options"]["Fixed Frame"] == "base_link"


@pytest.mark.skipif(
    shutil.which("rviz2") is None or shutil.which("xvfb-run") is None,
    reason="rviz2 and xvfb-run are required for the live RViz load smoke check",
)
def test_rviz2_loads_generated_config(tmp_path: Path) -> None:
    graph = _graph("turtlebot3_waffle_pi")
    result = generate_artifacts(graph, tmp_path / "out")
    timeout_bin = shutil.which("timeout")
    command = [
        "xvfb-run",
        "-a",
        "rviz2",
        "-d",
        str(result.output_dir / "robot.rviz"),
    ]
    if timeout_bin is not None:
        command = [timeout_bin, "8", *command]
    completed = subprocess.run(
        command,
        capture_output=True,
        text=True,
        timeout=20,
        check=False,
    )
    output = completed.stdout + completed.stderr
    assert "parse error" not in output.lower()
    assert "error" not in output.lower()
