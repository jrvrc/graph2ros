# Third-Party Licenses

`graph2ros` itself is licensed under the **Apache License, Version 2.0**.
All direct Python dependencies use permissive licenses compatible with
Apache-2.0. No GPL, AGPL, LGPL, or SSPL code or dependencies are used.

## Direct Python dependencies

| Project | SPDX identifier | Usage | License text |
| --- | --- | --- | --- |
| [pydantic](https://github.com/pydantic/pydantic) | MIT | Graph IR models, validation, JSON Schema export | https://github.com/pydantic/pydantic/blob/main/LICENSE |
| [PyYAML](https://github.com/yaml/pyyaml) | MIT | Device Catalog loading, ROS parameter YAML emission | https://github.com/yaml/pyyaml/blob/main/LICENSE |
| [Jinja2](https://github.com/pallets/jinja) | BSD-3-Clause | Static artifact templates (URDF/Xacro, YAML, launch) | https://github.com/pallets/jinja/blob/main/LICENSE.rst |
| [Typer](https://github.com/fastapi/typer) | MIT | Command-line interface | https://github.com/fastapi/typer/blob/master/LICENSE |

## External system tool (subprocess only, not linked or vendored)

| Project | SPDX identifier | Usage | License text |
| --- | --- | --- | --- |
| [Graphviz](https://graphviz.org/) (`dot` CLI) | EPL-2.0 | Parses DOT via `dot -Tjson0` and renders SVG via `dot -Tsvg`. Invoked strictly as an external subprocess; no source is vendored and no C library is linked. | https://graphviz.org/license/ |

Graphviz is a separate program installed by the user. Its EPL-2.0 license does
not apply to `graph2ros` itself. `graph2ros` communicates with it only over
process stdin/stdout and files.

## Development dependencies

| Project | SPDX identifier | Usage |
| --- | --- | --- |
| [pytest](https://github.com/pytest-dev/pytest) | MIT | Test runner |
| [ruff](https://github.com/astral-sh/ruff) | MIT | Linter and formatter checks |
| [mypy](https://github.com/python/mypy) | MIT | Static type checking |
| [types-PyYAML](https://github.com/python/typeshed) | Apache-2.0 | Type stubs for PyYAML (dev only) |
| [hatchling](https://github.com/pypa/hatch) | MIT | Build backend |

## Optional ROS 2 runtime integrations

These are **not** core dependencies. The core compiler and generator run
without ROS 2 installed. Imports are isolated in `graph2ros.ros` and loaded
lazily.

| Project | SPDX identifier | Usage |
| --- | --- | --- |
| ROS 2 `rclpy` | Apache-2.0 | Optional runtime node/client plumbing |
| ROS 2 `composition_interfaces` | Apache-2.0 | `LoadNode` / `UnloadNode` services |
| ROS 2 `lifecycle_msgs` | Apache-2.0 | Managed node lifecycle transitions |
| ROS 2 `controller_manager_msgs` | Apache-2.0 | Controller load/unload/switch services |
| ROS 2 `rcl_interfaces` | Apache-2.0 | Parameter updates, robot_description parameter |
| ROS 2 `tf2_ros` | BSD-3-Clause | `/tf_static` updates |
| ROS 2 `geometry_msgs` | Apache-2.0 | Transform messages |
| ROS 2 `std_srvs` | Apache-2.0 | Generic trigger service fallback |
| [better_launch](https://github.com/dfki-ric/better_launch) | MIT | Optional launch backend pattern |
| [sugarcoat / automatika_ros_sugar](https://github.com/automatika-robotics/sugarcoat) | MIT | Optional managed-node integration (`ReplaceTopic`, `ChangeParameter` services) |

## Design references (no code copied or dependency required)

| Project | SPDX identifier | Usage |
| --- | --- | --- |
| [clearpath_config](https://github.com/clearpathrobotics/clearpath_config) | BSD-3-Clause | Architectural reference for validated config IR + modular generators |
