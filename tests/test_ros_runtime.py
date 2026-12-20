from __future__ import annotations

import concurrent.futures
import logging
import subprocess
import sys
import threading
import time
import types
from pathlib import Path
from typing import Any

import pytest

from graph2ros.catalog import resolve_dot
from graph2ros.diff import (
    LoadNode,
    ReconcilePlan,
    RestartNode,
    RewireTopic,
    SwitchController,
    UpdateParams,
    UpdateRobotDescription,
    UpdateTF,
)
from graph2ros.errors import ReconcileError
from graph2ros.ir import NodeIR
from graph2ros.ros import (
    ComponentContainerExecutor,
    ControllerManagerExecutor,
    ExecutionResult,
    LoggingExecutor,
    ManagedNodeExecutor,
    TFAndDescriptionExecutor,
    apply_plan,
)
from graph2ros.ros import executors as executors_module
from graph2ros.ros.reconciler import (
    Reconciler,
    ReconcileSession,
    create_reconciler_node,
    load_snapshot,
)

REPO = Path(__file__).resolve().parents[1]
EXAMPLE = REPO / "examples" / "diff_drive" / "robot.dot"


class RecordingLogger:
    def __init__(self) -> None:
        self.infos: list[str] = []
        self.errors: list[str] = []
        self.warnings: list[str] = []

    def info(self, message: str, *args: Any) -> None:
        self.infos.append(message % args if args else message)

    def error(self, message: str, *args: Any) -> None:
        self.errors.append(message % args if args else message)

    def warning(self, message: str, *args: Any) -> None:
        self.warnings.append(message % args if args else message)


class StrictSingleMessageLogger:
    """Mimic rclpy's RcutilsLogger, which accepts only a single message string."""

    def __init__(self) -> None:
        self.messages: list[str] = []

    def info(self, message: str) -> None:
        self.messages.append(message)

    def error(self, message: str) -> None:
        self.messages.append(message)


class RecordingExecutor:
    def __init__(self, *, fail_on: str | None = None) -> None:
        self.actions: list[Any] = []
        self.prepared: list[Any] = []
        self.fail_on = fail_on

    def prepare(self, graph: Any) -> None:
        self.prepared.append(graph)

    def supports(self, action: Any) -> bool:
        return True

    def apply(self, action: Any) -> ExecutionResult:
        self.actions.append(action)
        success = action.type != self.fail_on
        return ExecutionResult(
            action_type=action.type,
            success=success,
            target=getattr(action, "node", None),
            detail="ok" if success else "planned failure",
        )


def test_ros_package_imports_without_loading_rclpy() -> None:
    code = (
        "import sys; import graph2ros.ros; import graph2ros.ros.reconciler; "
        "assert 'rclpy' not in sys.modules"
    )
    completed = subprocess.run(
        [sys.executable, "-c", code], capture_output=True, text=True, check=False
    )
    assert completed.returncode == 0, completed.stderr


def test_logging_executor_dry_run_and_apply_plan() -> None:
    current = resolve_dot(EXAMPLE)
    desired = current.model_copy(deep=True)
    desired.node_map["lidar_front"].params["rate"] = 20
    from graph2ros.diff import diff_graphs

    plan = diff_graphs(current, desired)
    logger = RecordingLogger()
    executor = LoggingExecutor(logger)
    results = apply_plan(plan, executor)
    assert len(results) == 1
    assert results[0].success
    assert results[0].action_type == "RestartNode"
    assert "dry-run" in results[0].detail
    assert logger.infos
    assert '"RestartNode"' in logger.infos[0]


def test_logging_executor_and_reconciler_support_ros_style_logger(
    tmp_path: Path,
) -> None:
    logger = StrictSingleMessageLogger()
    desired = resolve_dot(EXAMPLE).model_copy(deep=True)
    desired.node_map["lidar_front"].params["rate"] = 20
    plan = ReconcilePlan(actions=[RestartNode(node="lidar_front")])
    results = apply_plan(plan, LoggingExecutor(logger))
    assert results[0].success
    assert logger.messages and '"RestartNode"' in logger.messages[0]

    dot = tmp_path / "robot.dot"
    dot.write_text(EXAMPLE.read_text(), encoding="utf-8")
    logger2 = StrictSingleMessageLogger()
    reconciler = Reconciler(dot, executors=[LoggingExecutor(logger2)], logger=logger2)
    reconciler.initialize()
    dot.write_text(EXAMPLE.read_text().replace('rate="10"', 'rate="20"'), encoding="utf-8")
    outcome = reconciler.poll()
    assert outcome is not None
    assert outcome[1][0].success
    assert len(logger2.messages) >= 3


def test_reconcile_session_applies_and_updates_current() -> None:
    current = resolve_dot(EXAMPLE)
    desired = current.model_copy(deep=True)
    desired.node_map["lidar_front"].params["rate"] = 20
    executor = RecordingExecutor()
    session = ReconcileSession(current, [executor])
    plan, results = session.apply_desired(desired)
    assert [action.type for action in plan.actions] == ["RestartNode"]
    assert all(result.success for result in results)
    assert session.current.node_map["lidar_front"].params["rate"] == 20
    assert executor.prepared and executor.prepared[0] is desired
    assert len(session.history) == 1
    assert session.history[0].applied

    # Applying the same desired snapshot again is a no-op.
    plan2, results2 = session.apply_desired(desired)
    assert plan2.is_empty
    assert results2 == []


def test_reconcile_session_does_not_advance_on_failure() -> None:
    current = resolve_dot(EXAMPLE)
    desired = current.model_copy(deep=True)
    desired.node_map["lidar_front"].params["rate"] = 20
    executor = RecordingExecutor(fail_on="RestartNode")
    session = ReconcileSession(current, [executor])
    plan, results = session.apply_desired(desired)
    assert [action.type for action in plan.actions] == ["RestartNode"]
    assert not results[0].success
    assert session.current.node_map["lidar_front"].params["rate"] == 10
    assert session.history[0].applied is False


def test_apply_plan_reports_unsupported_action() -> None:
    plan = ReconcilePlan(actions=[LoadNode(node="x", kind="ros_node")])
    results = apply_plan(plan, [])
    assert len(results) == 1
    assert not results[0].success
    assert "No executor" in results[0].detail


def test_reconciler_file_watch_poll(tmp_path: Path) -> None:
    dot = tmp_path / "robot.dot"
    dot.write_text(EXAMPLE.read_text(), encoding="utf-8")
    logger = RecordingLogger()
    reconciler = Reconciler(dot, executors=[LoggingExecutor(logger)], logger=logger)
    initial = reconciler.initialize()
    assert initial.name == "diff_drive_bot"
    assert reconciler.poll() is None

    dot.write_text(EXAMPLE.read_text().replace('rate="10"', 'rate="25"'), encoding="utf-8")
    outcome = reconciler.poll()
    assert outcome is not None
    plan, results = outcome
    assert [action.type for action in plan.actions] == ["RestartNode"]
    assert results[0].success
    assert reconciler.current.node_map["lidar_front"].params["rate"] == 25
    assert reconciler.poll() is None

    # Invalid watch content raises loudly; fixing the file reconciles again.
    dot.write_text('digraph broken { a [kind="link"; }', encoding="utf-8")
    with pytest.raises(Exception) as exc_info:
        reconciler.poll()
    assert "Graphviz" in str(exc_info.value)
    dot.write_text(EXAMPLE.read_text().replace('rate="10"', 'rate="30"'), encoding="utf-8")
    outcome2 = reconciler.poll()
    assert outcome2 is not None
    assert outcome2[0].actions[0].type == "RestartNode"
    assert reconciler.current.node_map["lidar_front"].params["rate"] == 30
    assert logger.errors or logger.infos


def test_load_snapshot_json_and_validation(tmp_path: Path) -> None:
    graph = resolve_dot(EXAMPLE)
    manifest = tmp_path / "manifest.json"
    manifest.write_text(graph.model_dump_json(), encoding="utf-8")
    loaded = load_snapshot(manifest)
    assert loaded.name == graph.name
    bad = tmp_path / "bad.json"
    bad.write_text("{not json", encoding="utf-8")
    with pytest.raises(ReconcileError):
        load_snapshot(bad)
    bad_ext = tmp_path / "bad.txt"
    bad_ext.write_text("hello", encoding="utf-8")
    with pytest.raises(ReconcileError):
        load_snapshot(bad_ext)


def fake_srv_registry(monkeypatch: pytest.MonkeyPatch) -> None:
    class Request:
        pass

    class FakeSrv:
        Request = Request

    def fake_import(module_name: str, service_name: str) -> Any:
        if module_name.endswith(".srv") and service_name == "SetParameters":
            return FakeSrv
        return FakeSrv

    monkeypatch.setattr(executors_module, "_import_srv", fake_import)


def test_component_container_executor_load_and_unload(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[tuple[str, Any]] = []

    class FakeRequest:
        pass

    class FakeLoadNode:
        Request = FakeRequest

    class FakeUnloadNode:
        Request = FakeRequest

    def fake_import(module_name: str, service_name: str) -> Any:
        if service_name == "LoadNode":
            return FakeLoadNode
        if service_name == "UnloadNode":
            return FakeUnloadNode
        raise AssertionError(f"unexpected service {module_name}.{service_name}")

    monkeypatch.setattr(executors_module, "_import_srv", fake_import)
    assert (
        ComponentContainerExecutor(node=object())._container_service("load_node")
        == "/ComponentManager/_container/load_node"
    )
    executor = ComponentContainerExecutor(node=object(), container_name="/component_container")

    def fake_call(service: str, srv_type: Any, request: Any) -> Any:
        calls.append((service, request))
        if service.endswith("load_node"):
            return types.SimpleNamespace(success=True, unique_id=42)
        return types.SimpleNamespace(success=True)

    monkeypatch.setattr(executor, "_call_service", fake_call)
    load = LoadNode(node="slam", kind="ros_node", package="slam_toolbox", executable="slam")
    result = executor.apply(load)
    assert result.success
    service, request = calls[0]
    assert service == "/component_container/_container/load_node"
    assert request.package_name == "slam_toolbox"
    assert request.plugin_name == "slam"
    assert request.node_name == "slam"

    from graph2ros.diff import UnloadNode

    unload_result = executor.apply(UnloadNode(node="slam"))
    assert unload_result.success
    service2, request2 = calls[1]
    assert service2 == "/component_container/_container/unload_node"
    assert request2.unique_id == 42

    with pytest.raises(ReconcileError):
        executor.apply(UnloadNode(node="never_loaded"))

    # Service failure surfaces as a ReconcileError.
    def failing_call(service: str, srv_type: Any, request: Any) -> Any:
        return types.SimpleNamespace(success=False, error_message="boom")

    monkeypatch.setattr(executor, "_call_service", failing_call)
    with pytest.raises(ReconcileError, match="boom"):
        executor.apply(LoadNode(node="other", package="p", executable="e"))


def test_controller_manager_executor_operations(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: list[tuple[str, Any]] = []

    class FakeRequest:
        strictness = 0
        activate_asap = False
        timeout = types.SimpleNamespace(sec=0, nanosec=0)

    class FakeSrv:
        Request = FakeRequest

    monkeypatch.setattr(executors_module, "_import_srv", lambda mod, name: FakeSrv)
    executor = ControllerManagerExecutor(node=object())
    monkeypatch.setattr(
        executor,
        "_call_service",
        lambda service, srv_type, request: (
            calls.append((service, request)) or types.SimpleNamespace(ok=True)
        ),
    )
    load = SwitchController(
        controller="diff_drive_controller", operation="load", controller_type="t"
    )
    assert executor.apply(load).success
    assert [service for service, _ in calls] == [
        "/controller_manager/load_controller",
        "/controller_manager/configure_controller",
        "/controller_manager/switch_controller",
    ]
    assert calls[0][1].name == "diff_drive_controller"
    assert calls[1][1].name == "diff_drive_controller"
    assert calls[2][1].activate_controllers == ["diff_drive_controller"]
    assert calls[2][1].strictness == 2

    calls.clear()
    unload = SwitchController(controller="diff_drive_controller", operation="unload")
    assert executor.apply(unload).success
    assert [service for service, _ in calls] == [
        "/controller_manager/switch_controller",
        "/controller_manager/unload_controller",
    ]
    assert calls[0][1].deactivate_controllers == ["diff_drive_controller"]

    calls.clear()
    update = SwitchController(controller="diff_drive_controller", operation="update")
    assert executor.apply(update).success
    assert [service for service, _ in calls] == [
        "/controller_manager/switch_controller",
        "/controller_manager/switch_controller",
    ]
    assert calls[0][1].strictness == 2

    # Parameter changes are applied to the live controller node before the
    # controller is reactivated; unchanged parameters are not re-sent.
    calls.clear()

    def fake_call_with_results(service: str, srv_type: Any, request: Any) -> Any:
        calls.append((service, request))
        if service.endswith("/set_parameters"):
            return types.SimpleNamespace(
                results=[types.SimpleNamespace(successful=True, reason="")]
            )
        return types.SimpleNamespace(ok=True)

    monkeypatch.setattr(executor, "_call_service", fake_call_with_results)
    update_params = SwitchController(
        controller="diff_drive_controller",
        operation="update",
        params={"linear.x.max_velocity": 0.5, "wheel_radius": 0.015},
        previous={"linear.x.max_velocity": 1.0, "wheel_radius": 0.015},
    )
    result = executor.apply(update_params)
    assert result.success
    assert "linear.x.max_velocity" in result.detail
    assert [service for service, _ in calls] == [
        "/diff_drive_controller/set_parameters",
        "/controller_manager/switch_controller",
        "/controller_manager/switch_controller",
    ]
    sent = calls[0][1].parameters
    assert [param.name for param in sent] == ["linear.x.max_velocity"]
    assert sent[0].value.type == 3
    assert sent[0].value.double_value == 0.5

    # An unsuccessful SetParameters result is surfaced loudly.
    monkeypatch.setattr(
        executor,
        "_call_service",
        lambda service, srv_type, request: types.SimpleNamespace(
            results=[
                types.SimpleNamespace(successful=False, reason="read-only")
            ]
        ),
    )
    with pytest.raises(ReconcileError, match="read-only"):
        executor.apply(update_params)

    # Failure response raises.
    monkeypatch.setattr(
        executor,
        "_call_service",
        lambda service, srv_type, request: types.SimpleNamespace(ok=False),
    )
    with pytest.raises(ReconcileError):
        executor.apply(SwitchController(controller="c", operation="load"))


def test_call_service_waits_for_external_spin_without_nested_spin() -> None:
    class FakeClient:
        def __init__(self) -> None:
            self.future: concurrent.futures.Future[Any] = concurrent.futures.Future()

        def wait_for_service(self, timeout_sec: float | None = None) -> bool:
            return True

        def call_async(self, request: Any) -> concurrent.futures.Future[Any]:
            return self.future

    class FakeNode:
        _graph2ros_worker_thread = True

        def __init__(self) -> None:
            self.client = FakeClient()
            self.created: list[tuple[Any, str]] = []

        def create_client(self, srv_type: Any, service_name: str) -> FakeClient:
            self.created.append((srv_type, service_name))
            return self.client

    node = FakeNode()
    executor = ControllerManagerExecutor(node, timeout=0.5)
    response = types.SimpleNamespace(ok=True)

    def complete() -> None:
        time.sleep(0.02)
        node.client.future.set_result(response)

    thread = threading.Thread(target=complete)
    thread.start()
    assert executor._call_service("/svc", object, object()) is response
    thread.join()

    # A missing response times out cleanly instead of hanging the worker.
    executor_timeout = ControllerManagerExecutor(node, timeout=0.05)
    node.client = FakeClient()
    with pytest.raises(ReconcileError, match="timed out"):
        executor_timeout._call_service("/svc", object, object())


def test_managed_node_executor_sugarcoat_and_lifecycle(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[tuple[str, Any]] = []

    class Request:
        pass

    class ReplaceTopicRequest(Request):
        INPUT_TOPIC = 0
        OUTPUT_TOPIC = 1

        def __init__(self) -> None:
            self.direction = 0
            self.old_name = ""
            self.new_name = ""
            self.new_msg_type = ""

    class ChangeParameterRequest(Request):
        def __init__(self) -> None:
            self.name = ""
            self.value = ""
            self.keep_alive = False

    class ChangeStateRequest(Request):
        def __init__(self) -> None:
            self.transition = types.SimpleNamespace(id=0, label="")

    class ReplaceTopic:
        Request = ReplaceTopicRequest

    class ChangeParameter:
        Request = ChangeParameterRequest

    class ChangeState:
        Request = ChangeStateRequest

    class Transition:
        TRANSITION_DEACTIVATE = 4
        TRANSITION_CLEANUP = 2
        TRANSITION_CONFIGURE = 1
        TRANSITION_ACTIVATE = 3

    def fake_import(module_name: str, service_name: str) -> Any:
        if service_name == "ReplaceTopic":
            return ReplaceTopic
        if service_name == "ChangeParameter":
            return ChangeParameter
        if service_name == "ChangeState":
            return ChangeState
        if service_name == "Transition":
            return Transition
        raise AssertionError(f"unexpected {module_name}.{service_name}")

    monkeypatch.setattr(executors_module, "_import_srv", fake_import)
    executor = ManagedNodeExecutor(node=object(), node_name="slam")

    def fake_call(service: str, srv_type: Any, request: Any) -> Any:
        calls.append((service, request))
        return types.SimpleNamespace(success=True)

    monkeypatch.setattr(executor, "_call_service", fake_call)

    update = UpdateParams(node="slam", params={"max_range": 12.5, "enabled": True})
    assert executor.apply(update).success
    assert calls[0][0] == "/slam/update_config_parameter"
    assert calls[0][1].name == "enabled"
    assert calls[0][1].value == "true"
    assert calls[0][1].keep_alive is True
    assert calls[1][1].name == "max_range"
    assert calls[1][1].value == "12.5"

    calls.clear()
    rewire = RewireTopic(
        source="lidar_front",
        target="slam",
        operation="replace",
        topic="/sensors/lidar_front/scan",
        old_topic="/old/scan",
        target_port="scan",
        msg_type="sensor_msgs/msg/LaserScan",
    )
    assert executor.apply(rewire).success
    assert len(calls) == 1
    assert calls[0][0] == "/slam/change_topic"
    assert calls[0][1].direction == 0
    assert calls[0][1].old_name == "/old/scan"
    assert calls[0][1].new_name == "/sensors/lidar_front/scan"
    assert calls[0][1].new_msg_type == "sensor_msgs/msg/LaserScan"

    # With managed_nodes set, both endpoints are called with output/input direction.
    both = ManagedNodeExecutor(node=object(), managed_nodes=["lidar_front", "slam"])
    monkeypatch.setattr(both, "_call_service", fake_call)
    calls.clear()
    assert both.apply(rewire).success
    assert [service for service, _ in calls] == [
        "/lidar_front/change_topic",
        "/slam/change_topic",
    ]
    assert calls[0][1].direction == 1
    assert calls[1][1].direction == 0

    calls.clear()
    restart = RestartNode(node="slam")
    monkeypatch.setattr(executor, "_call_service", fake_call)
    assert executor.apply(restart).success
    assert [service for service, _ in calls] == ["/slam/change_state"] * 4
    assert [request.transition.id for _, request in calls] == [4, 2, 1, 3]

    # Response failure raises.
    monkeypatch.setattr(
        executor,
        "_call_service",
        lambda service, srv_type, request: types.SimpleNamespace(
            success=False, error_msg="bad topic"
        ),
    )
    with pytest.raises(ReconcileError, match="bad topic"):
        executor.apply(update)


def test_tf_and_description_executor(monkeypatch: pytest.MonkeyPatch) -> None:
    transforms: list[list[dict[str, Any]]] = []
    service_calls: list[tuple[str, Any]] = []

    class FakeValue:
        def __init__(self) -> None:
            self.type = 0
            self.string_value = ""

    class FakeParameter:
        def __init__(self) -> None:
            self.name = ""
            self.value = FakeValue()

    class SetParametersRequest:
        def __init__(self) -> None:
            self.parameters: list[Any] = []

    class SetParameters:
        Request = SetParametersRequest

    def fake_import(module_name: str, service_name: str) -> Any:
        if module_name == "rcl_interfaces.msg" and service_name == "Parameter":
            return FakeParameter
        if module_name == "rcl_interfaces.msg" and service_name == "ParameterValue":
            return FakeValue
        if module_name == "rcl_interfaces.srv" and service_name == "SetParameters":
            return SetParameters
        raise AssertionError(f"unexpected {module_name}.{service_name}")

    monkeypatch.setattr(executors_module, "_import_srv", fake_import)
    graph = resolve_dot(EXAMPLE)
    executor = TFAndDescriptionExecutor(node=object(), graph=graph)
    monkeypatch.setattr(
        executor,
        "_broadcast_static_transforms",
        lambda specs: transforms.append([dict(item) for item in specs]),
    )
    monkeypatch.setattr(
        executor,
        "_call_service",
        lambda service, srv_type, request: (
            service_calls.append((service, request))
            or types.SimpleNamespace(results=[types.SimpleNamespace(successful=True)])
        ),
    )

    tf_action = UpdateTF(
        node="lidar_front",
        operation="update",
        frame_id="lidar_front",
        parent="base_link",
        xyz=(0.2, 0.0, 0.1),
        rpy=(0.0, 0.0, 0.5),
    )
    result = executor.apply(tf_action)
    assert result.success
    assert len(transforms) == 1
    spec = transforms[0][0]
    assert spec["frame_id"] == "lidar_front"
    assert spec["parent"] == "base_link"
    assert spec["xyz"] == [0.2, 0.0, 0.1]
    assert spec["rpy"] == [0.0, 0.0, 0.5]

    remove = UpdateTF(node="lidar_front", operation="remove", old_frame_id="lidar_front")
    assert executor.apply(remove).success
    assert executor._static_transforms == {}

    description_action = UpdateRobotDescription(
        robot_name="diff_drive_bot", changed_nodes=["lidar_front"]
    )
    desc_result = executor.apply(description_action)
    assert desc_result.success
    service, request = service_calls[0]
    assert service == "/robot_state_publisher/set_parameters"
    assert request.parameters[0].name == "robot_description"
    assert "<robot" in request.parameters[0].value.string_value

    # Without a prepared graph/description the action fails loudly.
    bare = TFAndDescriptionExecutor(node=object())
    with pytest.raises(ReconcileError, match="requires a prepared desired graph"):
        bare.apply(description_action)


def test_create_reconciler_node_with_fake_rclpy(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    dot = tmp_path / "robot.dot"
    dot.write_text(EXAMPLE.read_text(), encoding="utf-8")
    logger = RecordingLogger()

    class FakeNode:
        def __init__(self, name: str) -> None:
            self.node_name = name
            self.timers: list[tuple[float, Any]] = []

        def get_logger(self) -> RecordingLogger:
            return logger

        def create_timer(self, period: float, callback: Any) -> Any:
            self.timers.append((period, callback))
            return object()

    fake_rclpy = types.ModuleType("rclpy")
    fake_rclpy_node = types.ModuleType("rclpy.node")
    fake_rclpy_node.Node = FakeNode  # type: ignore[attr-defined]
    fake_rclpy.node = fake_rclpy_node  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.node", fake_rclpy_node)

    node = create_reconciler_node(
        dot,
        node_name="test_reconciler",
        poll_interval=0.5,
        executors=[LoggingExecutor(logger)],
    )
    assert isinstance(node, FakeNode)
    assert node.node_name == "test_reconciler"
    assert node.timers[0][0] == 0.5
    assert node.reconciler.current.name == "diff_drive_bot"

    def wait_until(predicate: Any, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        raise AssertionError("condition not reached before timeout")

    dot.write_text(EXAMPLE.read_text().replace('rate="10"', 'rate="40"'), encoding="utf-8")
    callback = node.timers[0][1]
    callback()
    wait_until(
        lambda: node.reconciler.current.node_map["lidar_front"].params["rate"] == 40
    )
    assert node._poll_thread is not None
    node._poll_thread.join(timeout=1.0)

    # Poll errors are logged by the ROS node timer instead of escaping it.
    dot.write_text('digraph broken { a [kind="link"; }', encoding="utf-8")
    callback()
    wait_until(
        lambda: any("reconcile poll failed" in message for message in logger.errors)
    )


def test_tf_executor_tf_remove_and_robot_description_failure(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    graph = resolve_dot(EXAMPLE)
    executor = TFAndDescriptionExecutor(node=object(), graph=graph)
    published: list[list[dict[str, Any]]] = []
    monkeypatch.setattr(
        executor,
        "_broadcast_static_transforms",
        lambda specs: published.append([dict(item) for item in specs]),
    )
    add = UpdateTF(
        node="extra",
        operation="add",
        frame_id="extra",
        parent="base_link",
        xyz="0,0,0.1",
        rpy="0,0,0",
    )
    assert executor.apply(add).success
    assert published[0][0]["xyz"] == [0.0, 0.0, 0.1]
    remove = UpdateTF(node="extra", operation="remove", old_frame_id="extra")
    assert executor.apply(remove).success
    assert executor._static_transforms == {}
    assert len(published) == 1

    bad = UpdateTF(node="extra", operation="add", frame_id="", parent="base_link")
    with pytest.raises(ReconcileError):
        executor.apply(bad)

    # Invalid vector in an UpdateTF action is reported.
    bad_vector = UpdateTF(
        node="extra",
        operation="add",
        frame_id="extra",
        parent="base_link",
        xyz="1,2",
    )
    with pytest.raises(ReconcileError):
        executor.apply(bad_vector)


def test_add_node_to_loaded_ir_for_load_action_fields() -> None:
    node = NodeIR(name="new_node", kind="ros_node", category="node", pkg="p", executable="e")
    action = LoadNode(
        node=node.name,
        kind=node.kind,
        package=node.pkg,
        executable=node.executable,
        node_definition=node,
    )
    assert action.name == "new_node"
    assert action.node_definition is node
    assert logging.getLogger("graph2ros.test") is not None
