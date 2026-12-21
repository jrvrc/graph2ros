from __future__ import annotations

import ast
import json
import re
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.diff import diff_graphs
from graph2ros.dot_loader import render_svg
from graph2ros.generator import generate_artifacts
from graph2ros.validator import validate_graph

REPO = Path(__file__).resolve().parents[1]
EXAMPLE_DIRS = sorted(
    path for path in (REPO / "examples").iterdir() if (path / "robot.dot").is_file()
)


def _catalog_for(example_dir: Path) -> Path | None:
    catalog = example_dir / "catalog.yaml"
    return catalog if catalog.is_file() else None


@pytest.mark.parametrize(
    "example_dir", EXAMPLE_DIRS, ids=[path.name for path in EXAMPLE_DIRS]
)
def test_example_validates_builds_and_diff_is_noop(example_dir: Path, tmp_path: Path) -> None:
    dot_path = example_dir / "robot.dot"
    catalog_path = _catalog_for(example_dir)
    catalog = load_catalog(catalog_path)
    graph = resolve_dot(dot_path, catalog)

    report = validate_graph(graph, catalog=catalog)
    assert report.valid, report.format()

    result = generate_artifacts(graph, tmp_path / "build")
    files = {str(path.relative_to(result.output_dir)) for path in result.files}
    assert {
        "robot_manifest.json",
        "robot.urdf.xacro",
        "controllers.yaml",
        "robot.launch.py",
    } <= files

    manifest_payload = json.loads(
        (result.output_dir / "robot_manifest.json").read_text(encoding="utf-8")
    )
    assert manifest_payload["name"] == graph.name

    urdf_root = ET.parse(result.output_dir / "robot.urdf.xacro").getroot()
    assert urdf_root.tag == "robot"
    assert urdf_root.attrib["name"] == graph.name

    controllers = yaml.safe_load(
        (result.output_dir / "controllers.yaml").read_text(encoding="utf-8")
    )
    assert "controller_manager" in controllers
    for params_file in sorted((result.output_dir / "params").glob("*.yaml")):
        payload = yaml.safe_load(params_file.read_text(encoding="utf-8"))
        assert len(payload) == 1
        node_name, body = next(iter(payload.items()))
        assert node_name
        assert "ros__parameters" in body

    launch_text = (result.output_dir / "robot.launch.py").read_text(encoding="utf-8")
    ast.parse(launch_text)
    compile(launch_text, str(result.output_dir / "robot.launch.py"), "exec")

    svg_path = render_svg(dot_path, tmp_path / "graph.svg")
    svg_text = svg_path.read_text(encoding="utf-8")
    assert "<svg" in svg_text
    assert len(svg_text) > 500
    match = re.search(r'<svg width="([0-9.]+)pt" height="([0-9.]+)pt"', svg_text)
    assert match is not None
    width_pt, height_pt = float(match.group(1)), float(match.group(2))
    # Guard against ROS parameter names such as width/height being interpreted
    # by Graphviz as literal node dimensions (which produces huge empty SVGs).
    assert width_pt < 5000 and height_pt < 5000

    desired = resolve_dot(dot_path, catalog)
    plan = diff_graphs(graph, desired)
    assert plan.actions == []
    assert plan.is_empty

    xacro_bin = shutil.which("xacro")
    if xacro_bin is not None:
        completed = subprocess.run(
            [xacro_bin, str(result.output_dir / "robot.urdf.xacro")],
            capture_output=True,
            text=True,
            check=False,
        )
        assert completed.returncode == 0, completed.stderr
        assert ET.fromstring(completed.stdout).tag == "robot"
        check_urdf_bin = shutil.which("check_urdf")
        if check_urdf_bin is not None:
            generated_urdf = tmp_path / "generated.urdf"
            generated_urdf.write_text(completed.stdout, encoding="utf-8")
            checked = subprocess.run(
                [check_urdf_bin, str(generated_urdf)],
                capture_output=True,
                text=True,
                check=False,
            )
            assert checked.returncode == 0, checked.stderr


@pytest.mark.parametrize(
    "asset",
    [
        "asctec_hummingbird",
        "ros2_control_diffbot",
        "turtlebot3_waffle_pi",
        "unitree_g1",
        "unitree_go2",
        "ur5e",
    ],
)
def test_docs_assets_exist_and_graph_svg_has_light_background(asset: str) -> None:
    assets = REPO / "docs" / "assets"
    png = assets / f"{asset}_robot.png"
    svg = assets / f"{asset}_graph.svg"
    assert png.is_file()
    png_bytes = png.read_bytes()
    assert png_bytes.startswith(b"\x89PNG\r\n\x1a\n")
    png_width, png_height = struct.unpack(">II", png_bytes[16:24])
    assert (png_width, png_height) == (800, 600)
    assert svg.is_file()
    svg_text = svg.read_text(encoding="utf-8")
    assert "<svg" in svg_text
    assert "polygon fill=\"white\"" in svg_text
    match = re.search(r'<svg width="([0-9.]+)pt" height="([0-9.]+)pt"', svg_text)
    assert match is not None
    width_pt, height_pt = float(match.group(1)), float(match.group(2))
    assert width_pt < 5000 and height_pt < 5000
    assert max(width_pt / height_pt, height_pt / width_pt) < 3.5
