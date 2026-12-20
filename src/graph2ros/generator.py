"""Static ROS 2 artifact generator orchestrated with Jinja2 templates."""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml
from jinja2 import Environment, FileSystemLoader, StrictUndefined, Template

from .errors import GenerationError
from .ir import NodeIR, RobotGraphIR
from .validator import parse_spatial

_TEMPLATE_DIR = Path(__file__).with_name("templates")
_SAFE_YAML_KEY_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_.\-/]*$")
_SAFE_FILENAME_RE = re.compile(r"[^A-Za-z0-9_.-]+")


@dataclass
class GenerationResult:
    """Summary of generated static artifacts."""

    output_dir: Path
    files: list[Path] = field(default_factory=list)

    @property
    def manifest_path(self) -> Path:
        return self.output_dir / "robot_manifest.json"


def _json_scalar(value: Any) -> str:
    return json.dumps(value, ensure_ascii=False, default=str)


def _yaml_value(value: Any) -> str:
    return _json_scalar(value)


def _yaml_key(value: Any) -> str:
    text = str(value)
    if _SAFE_YAML_KEY_RE.match(text) and text.lower() not in {"true", "false", "null", "yes", "no"}:
        return text
    return _json_scalar(text)


def _pyrepr(value: Any) -> str:
    return repr(value)


def _merge_mappings(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    merged = dict(base)
    for key, value in override.items():
        if isinstance(merged.get(key), dict) and isinstance(value, dict):
            merged[key] = _merge_mappings(merged[key], value)
        else:
            merged[key] = value
    return merged


def _nest_dotted_params(params: dict[str, Any]) -> dict[str, Any]:
    """Convert dotted ROS parameter keys into nested YAML mappings.

    ROS 2 parameter files conventionally represent ``linear.x.max_velocity`` as
    nested ``linear: {x: {max_velocity: ...}}`` mappings. Recursively nests both
    dotted keys and any nested dictionaries already present in the value.
    """
    nested: dict[str, Any] = {}
    for raw_key, raw_value in params.items():
        key = str(raw_key)
        value = _nest_dotted_params(raw_value) if isinstance(raw_value, dict) else raw_value
        parts = key.split(".")
        if any(not part for part in parts):
            raise GenerationError(f"Invalid dotted parameter name: {key!r}")
        cursor = nested
        for part in parts[:-1]:
            existing = cursor.get(part)
            if existing is None:
                child: dict[str, Any] = {}
                cursor[part] = child
                cursor = child
            elif isinstance(existing, dict):
                cursor = existing
            else:
                raise GenerationError(
                    f"Parameter conflict: {key!r} nests under non-mapping key {part!r}"
                )
        leaf = parts[-1]
        if leaf in cursor:
            existing_leaf = cursor[leaf]
            if isinstance(existing_leaf, dict) and isinstance(value, dict):
                cursor[leaf] = _merge_mappings(existing_leaf, value)
            else:
                raise GenerationError(f"Parameter conflict: duplicate key {key!r}")
        else:
            cursor[leaf] = value
    return nested


def _render_yaml_param_lines(params: dict[str, Any], indent: int = 4) -> str:
    """Render nested ROS parameter mappings as indented YAML lines."""
    lines: list[str] = []

    def walk(mapping: dict[str, Any], level: int) -> None:
        for key, value in mapping.items():
            prefix = f"{' ' * level}{_yaml_key(key)}"
            if isinstance(value, dict):
                if value:
                    lines.append(f"{prefix}:")
                    walk(value, level + 2)
                else:
                    lines.append(f"{prefix}: {{}}")
            else:
                lines.append(f"{prefix}: {_yaml_value(value)}")

    walk(_nest_dotted_params(params), indent)
    return "\n".join(lines)


def _environment() -> Environment:
    env = Environment(
        loader=FileSystemLoader(str(_TEMPLATE_DIR)),
        autoescape=False,
        trim_blocks=True,
        lstrip_blocks=True,
        keep_trailing_newline=True,
        undefined=StrictUndefined,
    )
    env.filters["yaml_value"] = _yaml_value
    env.filters["yaml_key"] = _yaml_key
    env.filters["pyrepr"] = _pyrepr
    env.filters["yaml_param_lines"] = _render_yaml_param_lines
    return env


def _load_template(env: Environment, name: str) -> Template:
    try:
        return env.get_template(name)
    except Exception as exc:  # pragma: no cover - packaging invariant
        raise GenerationError(f"Unable to load template {name}: {exc}") from exc


def _vector(value: Any, *, node: NodeIR, field_name: str) -> tuple[float, float, float]:
    try:
        return parse_spatial(value, field_name=field_name)
    except ValueError as exc:
        raise GenerationError(f"Node '{node.name}': {exc}") from exc


def _number(value: Any, *, node: NodeIR, field_name: str, default: float) -> float:
    if value is None:
        return default
    if isinstance(value, bool):
        raise GenerationError(f"Node '{node.name}' has invalid {field_name}: {value!r}")
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise GenerationError(
            f"Node '{node.name}' has invalid {field_name}: {value!r}"
        ) from exc
    if not math.isfinite(number):
        raise GenerationError(f"Node '{node.name}' has non-finite {field_name}: {value!r}")
    return number


def _physical_nodes(graph: RobotGraphIR) -> list[NodeIR]:
    return [node for node in graph.nodes if node.is_physical]


def _optional_number(value: Any, *, node: NodeIR, field_name: str) -> float | None:
    if value is None:
        return None
    return _number(value, node=node, field_name=field_name, default=0.0)


def _link_context(node: NodeIR) -> dict[str, Any]:
    urdf = node.urdf
    geometry_type = (urdf.geometry if urdf is not None and urdf.geometry else "box").lower()
    raw_mass = node.mass if node.mass is not None else (urdf.mass if urdf else None)
    if geometry_type == "none":
        mass = _optional_number(raw_mass, node=node, field_name="mass")
    else:
        mass = _number(raw_mass, node=node, field_name="mass", default=1.0)

    if geometry_type == "cylinder":
        radius = _number(
            urdf.radius if urdf is not None else None,
            node=node,
            field_name="radius",
            default=0.05,
        )
        length = _number(
            urdf.length if urdf is not None else None,
            node=node,
            field_name="length",
            default=0.04,
        )
        geometry: dict[str, Any] = {
            "type": "cylinder",
            "radius": radius,
            "length": length,
        }
    elif geometry_type == "sphere":
        radius = _number(
            urdf.radius if urdf is not None else None,
            node=node,
            field_name="radius",
            default=0.05,
        )
        geometry = {"type": "sphere", "radius": radius}
    elif geometry_type == "none":
        geometry = {"type": "none"}
    else:
        raw_size = urdf.size if urdf is not None and urdf.size is not None else node.box
        if raw_size is None:
            size = (0.1, 0.1, 0.1)
        else:
            size = _vector(raw_size, node=node, field_name="geometry size")
        geometry = {"type": "box", "size": list(size)}

    # Simple isotropic inertia approximation sufficient for generated xacro.
    if mass is None:
        ixx = iyy = izz = 0.0
    elif geometry["type"] == "box" or geometry["type"] == "none":
        if geometry["type"] == "box":
            sx, sy, sz = geometry["size"]
        else:
            sx = sy = sz = 0.1
        ixx = mass * (sy * sy + sz * sz) / 12.0
        iyy = mass * (sx * sx + sz * sz) / 12.0
        izz = mass * (sx * sx + sy * sy) / 12.0
    elif geometry["type"] == "sphere":
        radius = geometry["radius"]
        ixx = iyy = izz = 0.4 * mass * radius * radius
    else:
        radius = geometry["radius"]
        length = geometry["length"]
        ixx = mass * (3.0 * radius * radius + length * length) / 12.0
        iyy = ixx
        izz = mass * radius * radius / 2.0
    return {
        "name": node.name,
        "mass": None if mass is None else round(mass, 6),
        "ixx": round(max(ixx, 1e-6), 6) if mass is not None else 0.0,
        "iyy": round(max(iyy, 1e-6), 6) if mass is not None else 0.0,
        "izz": round(max(izz, 1e-6), 6) if mass is not None else 0.0,
        "geometry": geometry,
    }


def _joint_name(node: NodeIR) -> str:
    return node.joint_name or f"{node.name}_joint"


def _ros2_control_context(node: NodeIR) -> dict[str, Any]:
    spec = node.ros2_control
    if spec is None:
        return {
            "name": node.name,
            "joint_name": _joint_name(node),
            "hardware_plugin": "mock_components/GenericSystem",
            "command_interfaces": ["velocity"],
            "state_interfaces": ["position", "velocity"],
        }
    return {
        "name": node.name,
        "joint_name": _joint_name(node),
        "hardware_plugin": spec.hardware_plugin,
        "command_interfaces": list(spec.command_interfaces),
        "state_interfaces": list(spec.state_interfaces),
    }


def _urdf_context(graph: RobotGraphIR) -> dict[str, Any]:
    physical = _physical_nodes(graph)
    link_names = {node.name for node in physical}
    links = [_link_context(node) for node in physical]
    joints: list[dict[str, Any]] = []
    for node in physical:
        if node.parent is None:
            continue
        if node.parent not in link_names:
            raise GenerationError(
                f"Node '{node.name}' has parent '{node.parent}' which is not a physical link"
            )
        urdf = node.urdf
        joint_type = (urdf.joint_type if urdf is not None else "fixed") or "fixed"
        xyz = _vector(node.xyz, node=node, field_name="xyz")
        rpy = _vector(node.rpy, node=node, field_name="rpy")
        axis = _vector(node.axis, node=node, field_name="axis")
        effort = _optional_number(
            urdf.effort if urdf is not None else None,
            node=node,
            field_name="effort",
        )
        velocity = _optional_number(
            urdf.velocity if urdf is not None else None,
            node=node,
            field_name="velocity",
        )
        joints.append(
            {
                "name": _joint_name(node),
                "parent": node.parent,
                "child": node.name,
                "type": joint_type,
                "xyz": list(xyz),
                "rpy": list(rpy),
                "axis": list(axis),
                "effort": 100.0 if effort is None else effort,
                "velocity": 20.0 if velocity is None else velocity,
                "lower": _optional_number(
                    urdf.lower if urdf is not None else None,
                    node=node,
                    field_name="lower",
                ),
                "upper": _optional_number(
                    urdf.upper if urdf is not None else None,
                    node=node,
                    field_name="upper",
                ),
                "damping": _optional_number(
                    urdf.damping if urdf is not None else None,
                    node=node,
                    field_name="damping",
                ),
                "friction": _optional_number(
                    urdf.friction if urdf is not None else None,
                    node=node,
                    field_name="friction",
                ),
            }
        )
    controls = [
        _ros2_control_context(node)
        for node in graph.nodes
        if node.ros2_control is not None
    ]
    return {"robot_name": graph.name, "links": links, "joints": joints, "ros2_control": controls}


def render_urdf(graph: RobotGraphIR) -> str:
    """Render ``robot.urdf.xacro`` content for a graph."""
    env = _environment()
    template = _load_template(env, "robot.urdf.xacro.j2")
    return template.render(**_urdf_context(graph))


def _controller_name(node: NodeIR, controller_type: str) -> str:
    override = node.params.get("controller_name", node.props.get("controller_name"))
    if override is not None:
        return str(override)
    if "diff_drive_controller" in controller_type or "diff_drive" in node.name:
        return "diff_drive_controller"
    return node.name


def _control_targets(
    graph: RobotGraphIR, controller: NodeIR, candidates: list[NodeIR]
) -> list[NodeIR]:
    candidate_map = {node.name: node for node in candidates}
    targets: list[NodeIR] = []
    seen: set[str] = set()
    for edge in graph.edges:
        if edge.kind != "control" or edge.source != controller.name:
            continue
        node = candidate_map.get(edge.target)
        if node is not None and node.name not in seen:
            targets.append(node)
            seen.add(node.name)
    return targets


def _wheel_positions(graph: RobotGraphIR, controller: NodeIR, motors: list[NodeIR]) -> list[NodeIR]:
    return _control_targets(graph, controller, motors)


def _kinematic_order(graph: RobotGraphIR, nodes: list[NodeIR]) -> list[NodeIR]:
    """Order physical nodes along the kinematic tree (parents before children)."""
    node_map = graph.node_map
    order_index = {node.name: index for index, node in enumerate(graph.nodes)}

    def depth(node: NodeIR) -> int:
        seen: set[str] = set()
        current: NodeIR | None = node
        value = 0
        while current is not None and current.parent is not None:
            if current.name in seen or current.parent not in node_map:
                break
            seen.add(current.name)
            value += 1
            current = node_map[current.parent]
        return value

    return sorted(
        nodes,
        key=lambda node: (depth(node), order_index.get(node.name, 0), node.name),
    )


def _string_list(value: Any) -> list[str]:
    if value is None:
        return []
    if isinstance(value, (list, tuple)):
        return [str(item).strip() for item in value if str(item).strip()]
    if isinstance(value, str):
        text = value.strip()
        if text.startswith("[") and text.endswith("]"):
            text = text[1:-1]
        parts = [part.strip().strip("'\"") for part in re.split(r"[,\s]+", text)]
        return [part for part in parts if part]
    return [str(value)]


def _common_interfaces(nodes: list[NodeIR], attr: str) -> list[str]:
    common: list[str] | None = None
    for node in nodes:
        spec = node.ros2_control
        if spec is None:
            return []
        interfaces = list(getattr(spec, attr))
        if common is None:
            common = interfaces
        else:
            common = [interface for interface in common if interface in interfaces]
    return common or []


def _jtc_command_interfaces(common: list[str]) -> list[str]:
    # JointTrajectoryController conventionally commands position only while
    # reading both position and velocity state feedback. Explicit
    # ``command_interfaces`` parameters can override this inference.
    if "position" in common:
        return ["position"]
    if "velocity" in common:
        return ["velocity"]
    if "effort" in common:
        return ["effort"]
    return common[:1]


def _jtc_state_interfaces(common: list[str]) -> list[str]:
    if "position" in common:
        selected: list[str] = [name for name in ("position", "velocity") if name in common]
        return selected or ["position"]
    if "velocity" in common:
        return ["velocity"]
    return common[:1]


def _uses_stamped_cmd_vel(graph: RobotGraphIR, controller: NodeIR) -> bool:
    """Infer ``diff_drive_controller`` velocity message type from its cmd_vel edge."""
    for edge in graph.edges:
        if edge.kind != "topic" or edge.target != controller.name:
            continue
        names = (edge.target_port, edge.port, edge.topic)
        if not any(name and "cmd_vel" in name for name in names):
            continue
        msg_type = (edge.msg_type or "").strip().lower()
        if msg_type.endswith("twiststamped"):
            return True
        if msg_type.endswith("twist"):
            return False
    # Modern ros2_control diff_drive_controller accepts TwistStamped by default.
    return True


def _controller_context(graph: RobotGraphIR) -> dict[str, Any]:
    motors = [node for node in graph.nodes if node.ros2_control is not None]
    manager_controllers: list[dict[str, str]] = []
    controller_params: list[dict[str, Any]] = []
    spawners: list[dict[str, str]] = []

    if motors:
        manager_controllers.append(
            {
                "name": "joint_state_broadcaster",
                "type": "joint_state_broadcaster/JointStateBroadcaster",
            }
        )
        controller_params.append({"name": "joint_state_broadcaster", "params": {}})
        spawners.append({"name": "joint_state_broadcaster", "ros_args": ""})

    for node in graph.nodes:
        controller_type_raw = node.params.get(
            "controller_type", node.props.get("controller_type")
        )
        if controller_type_raw is None:
            continue
        controller_type = str(controller_type_raw)
        controller_name = _controller_name(node, controller_type)
        params = {
            key: value
            for key, value in node.params.items()
            if key not in {"controller_type", "controller_name"}
        }
        controller_motors = _wheel_positions(graph, node, motors)
        if "diff_drive_controller" in controller_type:
            left_wheels = [
                motor for motor in controller_motors if "left" in motor.name.lower()
            ]
            right_wheels = [
                motor for motor in controller_motors if "right" in motor.name.lower()
            ]
            if not left_wheels and not right_wheels and controller_motors:
                sorted_motors = sorted(controller_motors, key=lambda item: item.name)
                left_wheels = sorted_motors[:1]
                right_wheels = sorted_motors[1:2]
            elif controller_motors:
                assigned = {motor.name for motor in left_wheels + right_wheels}
                remaining = [m for m in controller_motors if m.name not in assigned]
                if remaining:
                    if len(left_wheels) <= len(right_wheels):
                        left_wheels.extend(remaining)
                    else:
                        right_wheels.extend(remaining)

            params.setdefault(
                "left_wheel_names", [_joint_name(motor) for motor in left_wheels]
            )
            params.setdefault(
                "right_wheel_names", [_joint_name(motor) for motor in right_wheels]
            )
            params.setdefault("use_stamped_vel", _uses_stamped_cmd_vel(graph, node))
            if "wheel_separation" not in params:
                if len(left_wheels) == 1 and len(right_wheels) == 1:
                    left_y = _vector(
                        left_wheels[0].xyz, node=left_wheels[0], field_name="xyz"
                    )[1]
                    right_y = _vector(
                        right_wheels[0].xyz, node=right_wheels[0], field_name="xyz"
                    )[1]
                    params["wheel_separation"] = round(abs(left_y - right_y), 6)
                else:
                    params["wheel_separation"] = 0.0
            if "wheel_radius" not in params:
                candidates = left_wheels or right_wheels or controller_motors or motors
                wheel: NodeIR | None = candidates[0] if candidates else None
                if wheel is not None and wheel.urdf is not None and wheel.urdf.radius is not None:
                    params["wheel_radius"] = _number(
                        wheel.urdf.radius,
                        node=wheel,
                        field_name="radius",
                        default=0.05,
                    )
                else:
                    params["wheel_radius"] = 0.05
        elif "joint_trajectory_controller" in controller_type:
            ordered_motors = _kinematic_order(graph, controller_motors)
            if "joints" in params:
                params["joints"] = _string_list(params["joints"])
            else:
                if not ordered_motors:
                    raise GenerationError(
                        f"Controller node '{node.name}' uses {controller_type} but has no "
                        "controlled actuator edges and no explicit joints parameter"
                    )
                params["joints"] = [_joint_name(motor) for motor in ordered_motors]
            common_cmd = _common_interfaces(ordered_motors, "command_interfaces")
            common_state = _common_interfaces(ordered_motors, "state_interfaces")
            if "command_interfaces" in params:
                params["command_interfaces"] = _string_list(params["command_interfaces"])
            else:
                default_cmd = _jtc_command_interfaces(common_cmd)
                if default_cmd:
                    params["command_interfaces"] = default_cmd
            if "state_interfaces" in params:
                params["state_interfaces"] = _string_list(params["state_interfaces"])
            else:
                default_state = _jtc_state_interfaces(common_state)
                if default_state:
                    params["state_interfaces"] = default_state
        manager_controllers.append({"name": controller_name, "type": controller_type})
        controller_params.append({"name": controller_name, "params": params})
        remappings = _node_remappings(graph, node, private=True)
        spawners.append(
            {
                "name": controller_name,
                "ros_args": " ".join(
                    f"-r {source}:={target}" for source, target in remappings
                ),
            }
        )

    has_control = bool(manager_controllers)
    return {
        "update_rate": 100,
        "manager_controllers": manager_controllers,
        "controller_params": controller_params,
        "spawners": spawners,
        "has_control": has_control,
    }


def render_controllers_yaml(graph: RobotGraphIR) -> str:
    """Render ``controllers.yaml`` content for a graph."""
    env = _environment()
    template = _load_template(env, "controllers.yaml.j2")
    return template.render(**_controller_context(graph))


def _safe_filename(name: str) -> str:
    return _SAFE_FILENAME_RE.sub("_", name)


def _params_nodes(graph: RobotGraphIR) -> list[NodeIR]:
    return [
        node
        for node in graph.nodes
        if node.executable is not None or node.pkg is not None or node.params
    ]


def render_node_params(graph: RobotGraphIR) -> dict[str, str]:
    """Render per-node parameter YAML files keyed by relative output filename."""
    env = _environment()
    template = _load_template(env, "node_params.yaml.j2")
    result: dict[str, str] = {}
    for node in _params_nodes(graph):
        filename = f"params/{_safe_filename(node.name)}.yaml"
        result[filename] = template.render(node_name=node.name, params=node.params)
    return result


def _node_remappings(
    graph: RobotGraphIR, node: NodeIR, *, private: bool = False
) -> list[list[str]]:
    remappings: set[tuple[str, str]] = set()
    for edge in graph.edges:
        if edge.kind != "topic" or not edge.topic:
            continue
        if edge.source == node.name:
            from_topic = str(
                edge.source_port or edge.port or edge.topic.lstrip("/")
            )
            if private and not from_topic.startswith(("/", "~")):
                from_topic = f"~/{from_topic}"
            remappings.add((from_topic, edge.topic))
        if edge.target == node.name:
            from_topic = str(
                edge.target_port or edge.port or edge.topic.lstrip("/")
            )
            if private and not from_topic.startswith(("/", "~")):
                from_topic = f"~/{from_topic}"
            remappings.add((from_topic, edge.topic))
    return [list(item) for item in sorted(remappings)]


def _launch_context(graph: RobotGraphIR) -> dict[str, Any]:
    controller_ctx = _controller_context(graph)
    params_files = set(render_node_params(graph))
    nodes: list[dict[str, Any]] = []
    for node in graph.nodes:
        if not node.pkg or not node.executable:
            continue
        # controller_manager spawner nodes are represented by explicit spawner
        # actions generated from the controller context below.
        if node.pkg == "controller_manager" and node.executable == "spawner":
            continue
        params_file = f"params/{_safe_filename(node.name)}.yaml"
        if params_file not in params_files:
            params_file = ""
        nodes.append(
            {
                "name": node.name,
                "package": node.pkg,
                "executable": node.executable,
                "params_file": params_file,
                "remappings": _node_remappings(graph, node),
                "managed": node.managed,
                "interactive": node.interactive,
            }
        )
    return {
        "robot_name": graph.name,
        "nodes": nodes,
        "spawners": controller_ctx["spawners"],
        "has_control": controller_ctx["has_control"],
        "has_interactive_nodes": any(node["interactive"] for node in nodes),
    }


def render_launch_py(graph: RobotGraphIR) -> str:
    """Render ``robot.launch.py`` content for a graph."""
    env = _environment()
    template = _load_template(env, "robot.launch.py.j2")
    return template.render(**_launch_context(graph))


def generate_artifacts(graph: RobotGraphIR, out_dir: str | Path) -> GenerationResult:
    """Generate all static ROS 2 artifacts into ``out_dir``."""
    output_dir = Path(out_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    result = GenerationResult(output_dir=output_dir)

    manifest = graph.model_dump(mode="json")
    manifest_text = json.dumps(manifest, indent=2, sort_keys=True) + "\n"
    manifest_path = output_dir / "robot_manifest.json"
    manifest_path.write_text(manifest_text, encoding="utf-8")
    result.files.append(manifest_path)

    urdf_path = output_dir / "robot.urdf.xacro"
    urdf_path.write_text(render_urdf(graph), encoding="utf-8")
    result.files.append(urdf_path)

    controllers_path = output_dir / "controllers.yaml"
    controllers_text = render_controllers_yaml(graph)
    # Validate our YAML emission before writing so malformed output fails loudly.
    try:
        yaml.safe_load(controllers_text)
    except yaml.YAMLError as exc:  # pragma: no cover - template invariant
        raise GenerationError(f"Generated controllers.yaml is invalid YAML: {exc}") from exc
    controllers_path.write_text(controllers_text, encoding="utf-8")
    result.files.append(controllers_path)

    for relative_path, content in sorted(render_node_params(graph).items()):
        path = output_dir / relative_path
        path.parent.mkdir(parents=True, exist_ok=True)
        try:
            yaml.safe_load(content)
        except yaml.YAMLError as exc:  # pragma: no cover - template invariant
            raise GenerationError(f"Generated {relative_path} is invalid YAML: {exc}") from exc
        path.write_text(content, encoding="utf-8")
        result.files.append(path)

    launch_path = output_dir / "robot.launch.py"
    launch_path.write_text(render_launch_py(graph), encoding="utf-8")
    result.files.append(launch_path)

    return result
