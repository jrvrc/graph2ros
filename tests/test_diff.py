from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from typer.testing import CliRunner

from graph2ros.catalog import resolve_dot
from graph2ros.cli import app
from graph2ros.diff import (
    LoadNode,
    ReconcilePlan,
    RestartNode,
    RewireTopic,
    SwitchController,
    UnloadNode,
    UpdateParams,
    UpdateRobotDescription,
    UpdateTF,
    diff_graphs,
)
from graph2ros.generator import generate_artifacts
from graph2ros.ir import EdgeIR, NodeIR, RobotGraphIR

REPO = Path(__file__).resolve().parents[1]
EXAMPLE = REPO / "examples" / "diff_drive" / "robot.dot"


def example_ir() -> RobotGraphIR:
    return resolve_dot(EXAMPLE)


def action_types(plan: ReconcilePlan) -> list[str]:
    return [action.type for action in plan.actions]


def make_dot(tmp_path: Path, name: str, body: str) -> Path:
    path = tmp_path / name
    path.write_text(f"digraph bot {{\n{body}\n}}\n", encoding="utf-8")
    return path


def test_noop_diff_is_empty() -> None:
    graph = example_ir()
    plan = diff_graphs(graph, graph.model_copy(deep=True))
    assert plan.is_empty
    assert plan.actions == []


def test_adding_a_sensor_emits_load_rewire_tf_and_description() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    sensor = NodeIR(
        name="lidar_rear",
        kind="lidar",
        category="sensor",
        group="cluster_sensors",
        parent="base_link",
        frame_id="lidar_rear",
        xyz=(-0.16, 0.0, 0.12),
        rpy=(0.0, 0.0, 0.0),
        pkg="rplidar_ros",
        executable="rplidar_node",
        params={"frame_id": "lidar_rear", "rate": 10},
        urdf=current.node_map["lidar_front"].urdf.model_copy(deep=True)
        if current.node_map["lidar_front"].urdf
        else None,
    )
    desired.nodes.append(sensor)
    desired.edges.append(
        EdgeIR(
            source="lidar_rear",
            target="slam",
            port="scan",
            source_port="scan",
            target_port="scan",
            kind="topic",
            topic="/sensors/lidar_rear/scan",
            msg_type="sensor_msgs/msg/LaserScan",
            qos="sensor_data",
        )
    )

    plan = diff_graphs(current, desired)
    types = action_types(plan)
    assert types == [
        "LoadNode",
        "RewireTopic",
        "UpdateTF",
        "UpdateRobotDescription",
    ]
    load = plan.actions[0]
    assert isinstance(load, LoadNode)
    assert load.node == "lidar_rear"
    assert load.package == "rplidar_ros"
    assert load.executable == "rplidar_node"
    assert load.params["rate"] == 10
    assert load.node_definition is not None

    rewire = plan.actions[1]
    assert isinstance(rewire, RewireTopic)
    assert rewire.operation == "connect"
    assert rewire.source == "lidar_rear"
    assert rewire.target == "slam"
    assert rewire.topic == "/sensors/lidar_rear/scan"

    tf = plan.actions[2]
    assert isinstance(tf, UpdateTF)
    assert tf.node == "lidar_rear"
    assert tf.operation == "add"
    assert list(tf.xyz or []) == [-0.16, 0.0, 0.12]  # type: ignore[arg-type]

    description = plan.actions[3]
    assert isinstance(description, UpdateRobotDescription)
    assert "lidar_rear" in description.changed_nodes


def test_removing_a_node_emits_unload_and_related_cleanup() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    desired.nodes = [node for node in desired.nodes if node.name != "imu_base"]
    desired.edges = [
        edge for edge in desired.edges if edge.source != "imu_base" and edge.target != "imu_base"
    ]

    plan = diff_graphs(current, desired)
    types = action_types(plan)
    assert types[0] == "RewireTopic"
    assert "UnloadNode" in types
    assert "UpdateTF" in types
    assert "UpdateRobotDescription" in types
    unload = next(action for action in plan.actions if isinstance(action, UnloadNode))
    assert unload.node == "imu_base"
    disconnect = next(
        action
        for action in plan.actions
        if isinstance(action, RewireTopic) and action.operation == "disconnect"
    )
    assert (disconnect.source, disconnect.target) == ("imu_base", "ekf_odom")
    tf = next(action for action in plan.actions if isinstance(action, UpdateTF))
    assert tf.node == "imu_base"
    assert tf.operation == "remove"
    assert tf.old_parent == "base_link"


def test_removing_non_physical_node_does_not_update_tf_or_description() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    desired.nodes = [node for node in desired.nodes if node.name != "vision_node"]
    desired.edges = [edge for edge in desired.edges if edge.target != "vision_node"]
    plan = diff_graphs(current, desired)
    types = action_types(plan)
    assert "UnloadNode" in types
    assert "UpdateTF" not in types
    assert "UpdateRobotDescription" not in types


def test_changing_unmanaged_sensor_param_emits_restart_with_params() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    lidar = desired.node_map["lidar_front"]
    assert lidar.managed is False
    lidar.params["rate"] = 20

    plan = diff_graphs(current, desired)
    assert action_types(plan) == ["RestartNode"]
    restart = plan.actions[0]
    assert isinstance(restart, RestartNode)
    assert restart.node == "lidar_front"
    assert restart.params == {"rate": 20}
    assert restart.previous == {"rate": 10}


def test_changing_managed_node_param_emits_update_params() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    slam = desired.node_map["slam"]
    assert slam.managed is True
    slam.params["max_laser_range"] = 12.0
    plan = diff_graphs(current, desired)
    assert action_types(plan) == ["UpdateParams"]
    update = plan.actions[0]
    assert isinstance(update, UpdateParams)
    assert update.node == "slam"
    assert update.params == {"max_laser_range": 12.0}
    assert update.previous == {}


def test_swapping_topic_source_disconnects_old_and_connects_new() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    # Both lidar nodes exist, only the routing source changes.
    desired.edges = [
        edge
        for edge in desired.edges
        if not (edge.source == "lidar_front" and edge.target == "slam")
    ]
    desired.edges.append(
        EdgeIR(
            source="camera_front",
            target="slam",
            port="scan",
            source_port="scan",
            target_port="scan",
            kind="topic",
            topic="/sensors/camera_front/scan",
            msg_type="sensor_msgs/msg/LaserScan",
            qos="sensor_data",
        )
    )
    plan = diff_graphs(current, desired)
    types = action_types(plan)
    assert types == ["RewireTopic", "RewireTopic"]
    disconnect = plan.actions[0]
    connect = plan.actions[1]
    assert isinstance(disconnect, RewireTopic) and disconnect.operation == "disconnect"
    assert disconnect.source == "lidar_front"
    assert connect.type == "RewireTopic"
    assert isinstance(connect, RewireTopic) and connect.operation == "connect"
    assert connect.source == "camera_front"
    assert connect.topic == "/sensors/camera_front/scan"


def test_edge_topic_change_replaces_wiring() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    edge = next(
        edge
        for edge in desired.edges
        if edge.source == "teleop" and edge.target == "diff_drive_ctrl"
    )
    edge.topic = "/robot/cmd_vel"
    plan = diff_graphs(current, desired)
    assert action_types(plan) == ["RewireTopic"]
    replace = plan.actions[0]
    assert isinstance(replace, RewireTopic)
    assert replace.operation == "replace"
    assert replace.topic == "/robot/cmd_vel"
    assert replace.old_topic == "/cmd_vel"


def test_modifying_joint_transform_emits_tf_and_description() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    lidar = desired.node_map["lidar_front"]
    lidar.xyz = (0.25, 0.0, 0.15)
    plan = diff_graphs(current, desired)
    assert action_types(plan) == ["UpdateTF", "UpdateRobotDescription"]
    tf = plan.actions[0]
    assert isinstance(tf, UpdateTF)
    assert tf.operation == "update"
    assert tf.node == "lidar_front"
    assert list(tf.old_xyz or []) == [0.16, 0.0, 0.12]  # type: ignore[arg-type]
    assert list(tf.xyz or []) == [0.25, 0.0, 0.15]  # type: ignore[arg-type]
    description = plan.actions[1]
    assert isinstance(description, UpdateRobotDescription)
    assert description.changed_nodes == ["lidar_front"]


def test_controller_changes_emit_switch_controller() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    ctrl = desired.node_map["diff_drive_ctrl"]
    ctrl.params["wheel_separation"] = 0.4
    plan = diff_graphs(current, desired)
    assert action_types(plan) == ["SwitchController"]
    switch = plan.actions[0]
    assert isinstance(switch, SwitchController)
    assert switch.controller == "diff_drive_controller"
    assert switch.operation == "update"
    assert switch.params["wheel_separation"] == 0.4

    removed = current.model_copy(deep=True)
    removed.nodes = [node for node in removed.nodes if node.name != "diff_drive_ctrl"]
    removed.edges = [
        edge for edge in removed.edges if edge.source != "diff_drive_ctrl"
    ]
    plan_removed = diff_graphs(current, removed)
    unload = next(
        action
        for action in plan_removed.actions
        if isinstance(action, SwitchController)
    )
    assert unload.operation == "unload"
    assert unload.controller == "diff_drive_controller"


def test_adding_structural_link_only_updates_tf_and_description() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    desired.nodes.append(
        NodeIR(
            name="lidar_frame",
            kind="link",
            category="structural",
            parent="base_link",
            frame_id="lidar_frame",
            joint_name="lidar_frame_joint",
            xyz=(0.04, 0.0, 0.05),
        )
    )
    plan = diff_graphs(current, desired)
    assert action_types(plan) == ["UpdateTF", "UpdateRobotDescription"]
    tf = plan.actions[0]
    assert isinstance(tf, UpdateTF)
    assert tf.node == "lidar_frame"
    assert tf.operation == "add"
    description = plan.actions[1]
    assert isinstance(description, UpdateRobotDescription)
    assert description.changed_nodes == ["lidar_frame"]


def test_structural_link_custom_attrs_do_not_emit_runtime_actions() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    desired.node_map["base_link"].params["note"] = "chassis"
    plan = diff_graphs(current, desired)
    assert plan.is_empty


def test_plan_json_roundtrip_and_determinism() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    desired.nodes.append(
        NodeIR(name="extra", kind="ros_node", category="node", pkg="p", executable="e")
    )
    plan_a = diff_graphs(current, desired)
    plan_b = diff_graphs(current, desired)
    assert plan_a.model_dump(mode="json") == plan_b.model_dump(mode="json")
    roundtripped = ReconcilePlan.model_validate(
        json.loads(plan_a.model_dump_json())
    )
    assert roundtripped.model_dump(mode="json") == plan_a.model_dump(mode="json")
    assert roundtripped.actions[0].action == "LoadNode"


def test_cli_diff_manifest_to_desired_dot(tmp_path: Path) -> None:
    graph = example_ir()
    out_dir = tmp_path / "build"
    generate_artifacts(graph, out_dir)
    manifest = out_dir / "robot_manifest.json"

    runner = CliRunner()
    same = runner.invoke(app, ["diff", str(manifest), str(EXAMPLE)])
    assert same.exit_code == 0, same.output
    same_payload: dict[str, Any] = json.loads(same.output)
    assert same_payload["actions"] == []

    desired_dot = tmp_path / "desired.dot"
    desired_dot.write_text(
        EXAMPLE.read_text().replace('rate="10"', 'rate="20"'), encoding="utf-8"
    )
    changed = runner.invoke(app, ["diff", str(manifest), str(desired_dot)])
    assert changed.exit_code == 0, changed.output
    payload = json.loads(changed.output)
    assert payload["actions"][0]["type"] == "RestartNode"
    assert payload["actions"][0]["node"] == "lidar_front"
    assert payload["actions"][0]["params"] == {"rate": 20}

    output_file = tmp_path / "plan.json"
    written = runner.invoke(
        app,
        ["diff", str(manifest), str(desired_dot), "--output", str(output_file)],
    )
    assert written.exit_code == 0
    assert json.loads(output_file.read_text())["actions"][0]["type"] == "RestartNode"

    bad = tmp_path / "bad.json"
    bad.write_text("{not json", encoding="utf-8")
    failed = runner.invoke(app, ["diff", str(bad), str(EXAMPLE)])
    assert failed.exit_code == 1
    assert "Error:" in failed.output


def test_ignore_irrelevant_attrs_no_spurious_diff() -> None:
    current = example_ir()
    desired = current.model_copy(deep=True)
    # Group is organizational and does not affect runtime actions.
    desired.node_map["lidar_front"].group = "cluster_other"
    plan = diff_graphs(current, desired)
    assert plan.is_empty
