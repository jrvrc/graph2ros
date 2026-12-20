from __future__ import annotations

import ast
import json
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from graph2ros.catalog import load_catalog, resolve_dot
from graph2ros.diff import diff_graphs
from graph2ros.dot_loader import load_dot, render_svg
from graph2ros.generator import generate_artifacts
from graph2ros.validator import validate_graph

REPO = Path(__file__).resolve().parents[1]
EXAMPLE_DIRS = sorted(
    path for path in (REPO / "examples").iterdir() if (path / "robot.dot").is_file()
)
SVG_NS = "{http://www.w3.org/2000/svg}"
NUMBER_RE = re.compile(r"-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?")


def _catalog_for(example_dir: Path) -> Path | None:
    catalog = example_dir / "catalog.yaml"
    return catalog if catalog.is_file() else None


def _is_background(fill: str) -> bool:
    return fill.lower() in {"none", "white", "#fff", "#ffffff"}


def _polygon_area(points: list[tuple[float, float]]) -> float:
    if len(points) < 3:
        return 0.0
    return abs(
        sum(
            points[i][0] * points[(i + 1) % len(points)][1]
            - points[(i + 1) % len(points)][0] * points[i][1]
            for i in range(len(points))
        )
        / 2.0
    )


def test_readme_demo_gif_is_small_and_valid() -> None:
    gif = REPO / "docs" / "assets" / "demo.gif"
    assert gif.is_file()
    payload = gif.read_bytes()
    assert payload.startswith((b"GIF87a", b"GIF89a"))
    assert len(payload) < 2_000_000
    width = int.from_bytes(payload[6:8], "little")
    height = int.from_bytes(payload[8:10], "little")
    assert width >= 800 and height >= 300
    readme = (REPO / "README.md").read_text(encoding="utf-8")
    assert "docs/assets/demo.gif" in readme


@pytest.mark.parametrize(
    "example_dir", EXAMPLE_DIRS, ids=[path.name for path in EXAMPLE_DIRS]
)
def test_example_comments_build_diff_and_svg(example_dir: Path, tmp_path: Path) -> None:
    dot_path = example_dir / "robot.dot"
    dot_text = dot_path.read_text(encoding="utf-8")
    assert not re.search(r"(?m)^\s*#", dot_text), "DOT comments must use //, not #"
    assert "//" in dot_text

    catalog_path = _catalog_for(example_dir)
    catalog = load_catalog(catalog_path)
    graph = resolve_dot(dot_path, catalog)
    report = validate_graph(graph, catalog=catalog)
    assert report.valid, report.format()
    assert not report.warnings, report.format()

    result = generate_artifacts(graph, tmp_path / "build")
    manifest = json.loads(
        (result.output_dir / "robot_manifest.json").read_text(encoding="utf-8")
    )
    assert manifest["name"] == graph.name
    assert manifest["schema_version"] == "1"

    controllers = yaml.safe_load(
        (result.output_dir / "controllers.yaml").read_text(encoding="utf-8")
    )
    assert "controller_manager" in controllers
    for params_file in sorted((result.output_dir / "params").glob("*.yaml")):
        payload = yaml.safe_load(params_file.read_text(encoding="utf-8"))
        assert isinstance(payload, dict) and len(payload) == 1
        _, body = next(iter(payload.items()))
        assert "ros__parameters" in body

    urdf_root = ET.parse(result.output_dir / "robot.urdf.xacro").getroot()
    assert urdf_root.tag == "robot"
    assert urdf_root.attrib["name"] == graph.name

    launch_text = (result.output_dir / "robot.launch.py").read_text(encoding="utf-8")
    ast.parse(launch_text)
    compile(launch_text, str(result.output_dir / "robot.launch.py"), "exec")

    xacro_bin = shutil.which("xacro")
    if xacro_bin is not None:
        expanded = subprocess.run(
            [xacro_bin, str(result.output_dir / "robot.urdf.xacro")],
            capture_output=True,
            text=True,
            check=False,
        )
        assert expanded.returncode == 0, expanded.stderr
        expanded_root = ET.fromstring(expanded.stdout)
        assert expanded_root.tag == "robot"
        check_urdf_bin = shutil.which("check_urdf")
        if check_urdf_bin is not None:
            generated = tmp_path / "generated.urdf"
            generated.write_text(expanded.stdout, encoding="utf-8")
            checked = subprocess.run(
                [check_urdf_bin, str(generated)],
                capture_output=True,
                text=True,
                check=False,
            )
            assert checked.returncode == 0, checked.stderr

    plan = diff_graphs(graph, resolve_dot(dot_path, catalog))
    assert plan.actions == []

    svg_path = render_svg(dot_path, tmp_path / "graph.svg")
    svg_text = svg_path.read_text(encoding="utf-8")
    svg_root = ET.fromstring(svg_text)
    assert svg_root.tag == f"{SVG_NS}svg"
    width_match = re.fullmatch(r"([0-9.]+)pt", svg_root.attrib["width"])
    height_match = re.fullmatch(r"([0-9.]+)pt", svg_root.attrib["height"])
    assert width_match is not None and height_match is not None
    width_pt = float(width_match.group(1))
    height_pt = float(height_match.group(1))
    view_box = [float(value) for value in svg_root.attrib["viewBox"].split()]
    assert len(view_box) == 4
    view_w, view_h = view_box[2], view_box[3]
    assert view_w > 0 and view_h > 0
    assert 0.25 <= width_pt / height_pt <= 4.0

    view_area = view_w * view_h
    for polygon in svg_root.iter(f"{SVG_NS}polygon"):
        fill = polygon.attrib.get("fill", "")
        if _is_background(fill):
            continue
        points = [
            (float(x), float(y))
            for x, y in (
                pair.split(",", 1)
                for pair in polygon.attrib.get("points", "").split()
                if "," in pair
            )
        ]
        assert _polygon_area(points) / view_area <= 0.85

    # Catch giant node/cluster shapes such as a node colored #ede9fe rendered
    # at Graphviz width in inches. Filled paths must stay within the viewBox.
    for path in svg_root.iter(f"{SVG_NS}path"):
        fill = path.attrib.get("fill", "")
        if _is_background(fill):
            continue
        coords = [float(value) for value in NUMBER_RE.findall(path.attrib.get("d", ""))]
        xs = coords[0::2]
        ys = coords[1::2]
        if not xs or not ys:
            continue
        bbox_area = (max(xs) - min(xs)) * (max(ys) - min(ys))
        assert bbox_area / view_area <= 0.85

    for node_name in load_dot(dot_path).node_names:
        assert node_name in svg_text
