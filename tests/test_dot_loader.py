from __future__ import annotations

from pathlib import Path

import pytest

from graph2ros.dot_loader import (
    DotSyntaxError,
    RawDotGraph,
    load_dot,
    raw_json_to_graph,
    render_svg,
    run_dot_json,
)

REPO = Path(__file__).resolve().parents[1]
EXAMPLE = REPO / "examples" / "diff_drive" / "robot.dot"


def test_load_example_resolves_nodes_clusters_and_edges() -> None:
    graph = load_dot(EXAMPLE)

    assert isinstance(graph, RawDotGraph)
    assert graph.name == "diff_drive_bot"
    assert graph.directed is True
    assert graph.node_names == [
        "base_link",
        "lidar_front",
        "camera_front",
        "imu_base",
        "wheel_left",
        "wheel_right",
        "teleop",
        "diff_drive_ctrl",
        "ekf_odom",
        "slam",
        "vision_node",
    ]
    assert set(graph.clusters) == {
        "cluster_body",
        "cluster_sensors",
        "cluster_actuators",
        "cluster_compute",
    }
    assert graph.clusters["cluster_sensors"].label == "Sensors"
    assert graph.clusters["cluster_sensors"].nodes == [
        "lidar_front",
        "camera_front",
        "imu_base",
    ]

    lidar = graph.nodes_by_name["lidar_front"]
    assert lidar.group == "cluster_sensors"
    assert lidar.attrs["kind"] == "lidar"
    assert lidar.attrs["parent"] == "base_link"
    assert lidar.attrs["rate"] == "10"
    assert graph.nodes_by_name["base_link"].group == "cluster_body"
    assert graph.nodes_by_name["slam"].group == "cluster_compute"

    # Edges reference integer _gvid IDs in Graphviz JSON and must be resolved.
    assert all(isinstance(edge.tail, str) and isinstance(edge.head, str) for edge in graph.edges)
    teleop_edge = next(
        edge for edge in graph.edges if edge.tail == "teleop" and edge.head == "diff_drive_ctrl"
    )
    assert teleop_edge.attrs["port"] == "cmd_vel"
    assert teleop_edge.attrs["msg_type"] == "geometry_msgs/msg/TwistStamped"
    assert teleop_edge.attrs["qos"] == "reliable"
    control_edges = [
        (edge.tail, edge.head)
        for edge in graph.edges
        if edge.tail == "diff_drive_ctrl" and edge.attrs.get("port") == "velocity"
    ]
    assert sorted(control_edges) == [
        ("diff_drive_ctrl", "wheel_left"),
        ("diff_drive_ctrl", "wheel_right"),
    ]


def test_raw_payload_keeps_custom_attrs_and_drops_layout_keys() -> None:
    dot = """digraph custom {
      subgraph cluster_group { label="Group"; custom_cluster="yes";
        alpha [kind="link", foo="bar", baz="42"];
      }
      beta [kind="lidar", my_flag="true"];
      alpha -> beta [label="scan", port="scan", custom_edge="kept"];
    }
    """
    path = Path("/tmp/opencode/custom_attrs.dot")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(dot)
    graph = load_dot(path)

    alpha = graph.nodes_by_name["alpha"]
    assert alpha.group == "cluster_group"
    assert alpha.attrs["foo"] == "bar"
    assert alpha.attrs["baz"] == "42"
    assert "pos" not in alpha.attrs
    assert "width" not in alpha.attrs
    assert "_gvid" not in alpha.attrs
    beta = graph.nodes_by_name["beta"]
    assert beta.attrs["my_flag"] == "true"
    edge = graph.edges[0]
    assert (edge.tail, edge.head) == ("alpha", "beta")
    assert edge.attrs["custom_edge"] == "kept"
    assert "pos" not in edge.attrs
    assert "lp" not in edge.attrs
    assert graph.clusters["cluster_group"].attrs["custom_cluster"] == "yes"


def test_raw_json_roundtrip_and_to_dict() -> None:
    payload = run_dot_json(EXAMPLE)
    graph = raw_json_to_graph(payload)
    data = graph.to_dict()
    assert data["name"] == "diff_drive_bot"
    assert data["clusters"]["cluster_body"]["label"] == "Chassis"
    assert data["nodes"][0]["name"] == "base_link"
    assert len(data["edges"]) == 13


def test_invalid_dot_raises_clean_syntax_error() -> None:
    bad = Path("/tmp/opencode/bad.dot")
    bad.parent.mkdir(parents=True, exist_ok=True)
    bad.write_text('digraph broken { a [kind="link"; }\n')
    with pytest.raises(DotSyntaxError) as exc_info:
        load_dot(bad)
    err = exc_info.value
    assert err.returncode != 0
    assert "syntax" in str(err).lower() or "error" in str(err).lower()
    assert err.stderr.strip()
    assert str(bad) in str(err)


def test_missing_file_and_invalid_graphviz_json(tmp_path: Path) -> None:
    with pytest.raises(Exception) as missing:
        load_dot(tmp_path / "missing.dot")
    assert "not found" in str(missing.value).lower()

    with pytest.raises(Exception) as bad_payload:
        raw_json_to_graph({"objects": "not-a-list"})
    assert "objects" in str(bad_payload.value)


def test_render_svg(tmp_path: Path) -> None:
    svg = tmp_path / "robot.svg"
    result = render_svg(EXAMPLE, svg)
    assert result == svg
    text = svg.read_text()
    assert "<svg" in text
    assert "</svg>" in text
