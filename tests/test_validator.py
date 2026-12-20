from __future__ import annotations

import json
from pathlib import Path

from typer.testing import CliRunner

from graph2ros.catalog import resolve_dot
from graph2ros.cli import app
from graph2ros.ir import RobotGraphIR
from graph2ros.validator import parse_spatial, validate_graph

REPO = Path(__file__).resolve().parents[1]
EXAMPLE = REPO / "examples" / "diff_drive" / "robot.dot"


def make_dot(tmp_path: Path, name: str, body: str, graph_name: str = "test_bot") -> Path:
    path = tmp_path / name
    path.write_text(f"digraph {graph_name} {{\n{body}\n}}\n", encoding="utf-8")
    return path


def codes(ir: RobotGraphIR, **kwargs: object) -> list[str]:
    report = validate_graph(ir, **kwargs)  # type: ignore[arg-type]
    return [issue.code for issue in report.errors]


def test_example_validates_cleanly() -> None:
    ir = resolve_dot(EXAMPLE)
    report = validate_graph(ir)
    assert report.valid
    assert report.ok
    assert report.is_valid
    assert report.errors == []
    assert report.format() == "valid"


def test_parse_spatial_accepts_valid_and_rejects_invalid() -> None:
    assert parse_spatial("1,2.5,-3") == (1.0, 2.5, -3.0)
    assert parse_spatial("1 2.5 -3") == (1.0, 2.5, -3.0)
    assert parse_spatial([0, 1, 2]) == (0.0, 1.0, 2.0)
    for bad in ("1,2", "1,2,x", "", "1,2,3,4", [1, 2], "nan,0,0"):
        try:
            parse_spatial(bad)
        except ValueError:
            pass
        else:  # pragma: no cover
            raise AssertionError(f"expected failure for {bad!r}")


def test_unknown_kind_error_and_allow_flag(tmp_path: Path) -> None:
    dot = make_dot(
        tmp_path,
        "unknown.dot",
        'base [kind="link", frame="base"];\nweird [kind="bogus", parent="base"];',
    )
    ir = resolve_dot(dot)
    assert "unknown_kind" in codes(ir)
    assert validate_graph(ir, allow_unknown_kinds=True).valid


def test_duplicate_frame_and_missing_parent(tmp_path: Path) -> None:
    dot = make_dot(
        tmp_path,
        "frames.dot",
        """
        base [kind="link", frame="base"];
        a [kind="imu", parent="base", frame="dup"];
        b [kind="imu", parent="ghost", frame="dup"];
        """,
    )
    ir = resolve_dot(dot)
    found = codes(ir)
    assert "duplicate_frame" in found
    assert "missing_parent" in found
    assert any("ghost" in issue.message for issue in validate_graph(ir).errors)


def test_parent_cycle_is_reported() -> None:
    ir = resolve_dot(EXAMPLE)
    broken = ir.model_copy(deep=True)
    base = broken.node_map["base_link"]
    base.parent = "lidar_front"
    found = codes(broken)
    assert "parent_cycle" in found


def test_invalid_spatial_vectors(tmp_path: Path) -> None:
    dot = make_dot(
        tmp_path,
        "spatial.dot",
        """
        base [kind="link", frame="base", box="1,2", xyz="0,0,0"];
        a [kind="imu", parent="base", frame="a", xyz="0,0", rpy="a,b,c", axis="0,0"];
        b [kind="motor", parent="base", frame="b", xyz="0,0,0", box="0,1,2,3"];
        """,
    )
    ir = resolve_dot(dot)
    report = validate_graph(ir)
    invalid = [issue for issue in report.errors if issue.code == "invalid_spatial"]
    assert len(invalid) >= 5
    assert any("box" in issue.message and "base" in issue.message for issue in invalid)
    assert any("xyz" in issue.message and "'a'" in issue.message for issue in invalid)
    assert any("rpy" in issue.message for issue in invalid)
    assert any("axis" in issue.message for issue in invalid)


def test_qos_and_msg_type_errors() -> None:
    ir = resolve_dot(EXAMPLE)
    broken = ir.model_copy(deep=True)
    scan_edge = next(
        edge
        for edge in broken.edges
        if edge.source == "lidar_front" and edge.target == "slam"
    )
    scan_edge.msg_type = "std_msgs/msg/String"
    scan_edge.qos = "reliable"
    report = validate_graph(broken)
    found = [issue.code for issue in report.errors]
    assert "msg_type_mismatch" in found
    assert "qos_incompatible" in found

    unknown_qos_ir = resolve_dot(EXAMPLE)
    edge2 = next(
        edge
        for edge in unknown_qos_ir.edges
        if edge.source == "lidar_front" and edge.target == "slam"
    )
    edge2.qos = "does_not_exist"
    assert "unknown_qos" in codes(unknown_qos_ir)

    port_qos_ir = resolve_dot(EXAMPLE)
    port = port_qos_ir.node_map["lidar_front"].get_port("scan")
    assert port is not None
    port.qos = "bad_profile"
    assert "unknown_qos" in codes(port_qos_ir)


def test_qos_override_compatible_direction() -> None:
    ir = resolve_dot(EXAMPLE)
    # EKF odom edge uses reliable; overriding to sensor_data (best effort
    # subscriber) is compatible with a reliable publisher.
    broken = ir.model_copy(deep=True)
    edge = next(
        edge
        for edge in broken.edges
        if edge.source == "diff_drive_ctrl" and edge.target == "ekf_odom"
    )
    edge.qos = "sensor_data"
    assert "qos_incompatible" not in codes(broken)


def test_control_edges_do_not_require_dds_attributes() -> None:
    ir = resolve_dot(EXAMPLE)
    for edge in ir.edges:
        if edge.kind == "control":
            assert edge.msg_type is None
            assert edge.topic is None
    # The example has actuator control edges and still validates cleanly.
    assert validate_graph(ir).valid

    broken = ir.model_copy(deep=True)
    control = next(edge for edge in broken.edges if edge.kind == "control")
    control.target_port = "torque"
    control.port = "torque"
    assert "invalid_control_interface" in codes(broken)


def test_cli_validate_and_schema(tmp_path: Path) -> None:
    runner = CliRunner()
    result = runner.invoke(app, ["validate", str(EXAMPLE)])
    assert result.exit_code == 0
    assert "Valid: diff_drive_bot" in result.output

    bad_state = make_dot(
        tmp_path,
        "bad.dot",
        'base [kind="link", frame="base", xyz="1,2"];',
    )
    result_bad = runner.invoke(app, ["validate", str(bad_state)])
    assert result_bad.exit_code == 1
    assert "invalid_spatial" in result_bad.output

    result_json = runner.invoke(app, ["validate", str(EXAMPLE), "--json"])
    assert result_json.exit_code == 0
    payload = json.loads(result_json.output)
    assert payload["valid"] is True

    unknown = make_dot(
        tmp_path,
        "unknown.dot",
        'base [kind="link", frame="base"];\nweird [kind="bogus", parent="base"];',
    )
    assert runner.invoke(app, ["validate", str(unknown)]).exit_code == 1
    allowed = runner.invoke(app, ["validate", str(unknown), "--allow-unknown-kinds"])
    assert allowed.exit_code == 0

    schema_result = runner.invoke(app, ["schema"])
    assert schema_result.exit_code == 0
    schema = json.loads(schema_result.output)
    assert schema["title"] == "RobotGraphIR"
    assert "nodes" in schema["properties"]
    assert "edges" in schema["properties"]

    schema_file = tmp_path / "schema.json"
    written = runner.invoke(app, ["schema", "--output", str(schema_file)])
    assert written.exit_code == 0
    assert json.loads(schema_file.read_text())["title"] == "RobotGraphIR"


def test_cli_validate_reports_dot_syntax_error(tmp_path: Path) -> None:
    bad = tmp_path / "syntax.dot"
    bad.write_text("digraph broken { a [kind=\"link\"; }\n", encoding="utf-8")
    result = CliRunner().invoke(app, ["validate", str(bad)])
    assert result.exit_code == 1
    assert "Error:" in result.output
    assert "Graphviz" in result.output
