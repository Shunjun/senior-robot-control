"""Audit fixed message seams; this supplemental scan never replaces strict mypy."""

from __future__ import annotations

import argparse
import ast
import re
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDK_NODE_BASE_EXCEPTIONS = {
    "ros2/src/senior_motion_control/senior_motion_control/command_node.py": "CommandNode",
    "ros2/src/senior_motion_control/senior_motion_control/safety_node.py": "SafetyGate",
    "ros2/src/senior_navigation/senior_navigation/navigation_adapter.py": (
        "create_navigation_node.NavigationNode"
    ),
}
SDK_NODE_EXPLANATION = "Humble SDK Node has no static type metadata."


def sdk_node_exception_lines(tree: ast.Module, source: str, relative: str) -> set[int]:
    """Approve only the three actual untyped external SDK inheritance expressions."""
    qualified = SDK_NODE_BASE_EXCEPTIONS.get(relative)
    if qualified is None:
        return set()
    found: list[ast.ClassDef] = []

    def visit(node: ast.AST, scope: tuple[str, ...] = ()) -> None:
        if isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            scope = (*scope, node.name)
            if isinstance(node, ast.ClassDef) and ".".join(scope) == qualified:
                found.append(node)
        for child in ast.iter_child_nodes(node):
            visit(child, scope)

    visit(tree)
    if len(found) != 1:
        raise RuntimeError(f"SDK Node exception class missing/duplicated: {relative}:{qualified}")
    node = found[0]
    sdk_imports = [
        imported
        for imported in ast.walk(tree)
        if isinstance(imported, ast.ImportFrom)
        and imported.module == "rclpy.node"
        and any(name.name == "Node" and name.asname is None for name in imported.names)
    ]
    rebound = any(
        isinstance(item, ast.Name)
        and isinstance(item.ctx, ast.Store)
        and item.id == "Node"
        or isinstance(item, (ast.ClassDef, ast.FunctionDef))
        and item.name == "Node"
        for item in ast.walk(tree)
    )
    if (
        len(sdk_imports) != 1
        or rebound
        or node.keywords
        or len(node.bases) != 1
        or not isinstance(node.bases[0], ast.Name)
        or node.bases[0].id != "Node"
    ):
        raise RuntimeError(f"SDK Node inheritance exception changed: {relative}:{qualified}")
    expected = f"class {node.name}(Node):  # type: ignore[misc]  # {SDK_NODE_EXPLANATION}"
    if source.splitlines()[node.lineno - 1].strip() != expected:
        raise RuntimeError(f"SDK Node exception code/explanation changed: {relative}:{qualified}")
    return {node.lineno}


# Limit this audit to message interfaces, not historical control algorithm internals.
TARGETS = (
    "cloud/src/cloud/relay.py",
    "senior_control/src/vehicle_manager/agent/supervisor.py",
    "senior_control/src/vehicle_manager/agent/local_clients.py",
    "vehicle_core/process_resources.py",
    "vehicle_core/runtime_state.py",
    "vehicle_core/pose_history.py",
    "ros2/src/senior_perception/senior_perception/geometry_contracts.py",
    "ros2/src/senior_perception/senior_perception/scan_access.py",
    "ros2/src/senior_mapping/senior_mapping/messages.py",
    "ros2/src/senior_mapping/senior_mapping/backend_messages.py",
    "ros2/src/senior_motion_control/senior_motion_control/report_projection.py",
    "ros2/src/senior_motion_control/senior_motion_control/runtime_reports.py",
    "ros2/src/senior_motion_estimation/senior_motion_estimation/reference_messages.py",
    "ros2/src/senior_perception/senior_perception/learning_wire.py",
    "ros2/src/senior_perception/senior_perception/learning_client.py",
    "ros2/src/senior_perception/senior_perception/learning_service.py",
)
# Exact scopes for fixed interfaces embedded in historical Node/algorithm modules.
SCOPES = {
    "ros2/src/senior_mapping/senior_mapping/catalog_api.py": ("CatalogEndpoint.request",),
    "ros2/src/senior_mapping/senior_mapping/ros_runtime.py": ("RosMappingBackend.request",),
    "ros2/src/senior_motion_control/senior_motion_control/vehicle_diagnostics.py": (
        "CoreDiagnostics._publish_runtime",
        "CoreDiagnostics.report_status",
    ),
}


@dataclass(frozen=True)
class Finding:
    path: str
    function: str
    operation: str
    anchor: str
    line: int


@dataclass(frozen=True)
class Permission:
    path: str
    function: str
    operation: str
    anchor: str
    reason: str
    count: int = 1


# Each permission names one operation and its exact AST expression, never a package glob.
PERMISSIONS: tuple[Permission, ...] = (
    Permission(
        "vehicle_core/runtime_state.py",
        "MotionRuntimeState.serialize_schema",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/base.py",
        "OpenBody",
        "dynamic-json-field",
        "__pydantic_extra__: JsonObject",
        "Existing unknown JSON extension fields; known fields retain concrete types.",
    ),
    Permission(
        "contracts/src/senior_contracts/json_types.py",
        "serialized_object",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/manual.py",
        "EmptyPayload.serialize_authority",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/manual.py",
        "SimpleEnvelope.serialize_context",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/manual.py",
        "ManualIntentEnvelope.serialize_context",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/responses.py",
        "ResponseFields.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/responses.py",
        "TypedResponseEnvelope.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/settings.py",
        "SettingsEnvelopeBase.serialize_context",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "TaskExecutionView.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "ModuleFault",
        "dynamic-json-field",
        "__pydantic_extra__: JsonObject",
        "Existing unknown JSON extension fields; known fields retain concrete types.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "ModuleFault.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "VehicleUI",
        "dynamic-json-field",
        "__pydantic_extra__: JsonObject",
        "Existing unknown JSON extension fields; known fields retain concrete types.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "VehicleUI.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "LocalObservations.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/snapshot.py",
        "SnapshotPayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/tasks.py",
        "TaskEditBody.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/tasks.py",
        "TaskSummaryPayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/wire.py",
        "SettingsApplyPayload",
        "dynamic-json-field",
        "values: JsonObject",
        "//Compatible: legacy input revalidated by concrete Frame; absent from Frame/registry.",
    ),
    Permission(
        "contracts/src/senior_contracts/wire.py",
        "OperationPayload",
        "dynamic-json-field",
        "body: JsonObject = Field(default_factory=dict)",
        "//Compatible: legacy input revalidated by concrete Frame; absent from Frame/registry.",
    ),
    Permission(
        "contracts/src/senior_contracts/wire.py",
        "WorkspacePayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/wire.py",
        "ResponsePayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/workspace.py",
        "WaypointListPayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/workspace.py",
        "MapManifestPayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/workspace.py",
        "MapTilePayload.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/workspace.py",
        "RasterEnvelope.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "contracts/src/senior_contracts/workspace.py",
        "MapManifestData.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/catalog_api.py",
        "CatalogEndpoint.request",
        "broad-interface",
        "dict[str, object]",
        "//Compatible: legacy codec decodes before typed owner; real clients use typed methods.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/catalog_api.py",
        "CatalogEndpoint.request",
        "kwargs-interface",
        "fields: JsonValue",
        "//Compatible: legacy codec decodes before typed owner; real clients use typed methods.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/catalog_api.py",
        "CatalogEndpoint.request",
        "fixed-dict-validation",
        "TypeAdapter(MapWriteRequest).validate_python({'v': 1, 'type': kind, **fields})",
        "//Compatible: legacy codec decodes before typed owner; real clients use typed methods.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/messages.py",
        "sdk_text",
        "sdk-field-read",
        "getattr(value, name)",
        "SDK raw field; strict primitive adapters validate before concrete projection.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/messages.py",
        "sdk_field",
        "sdk-field-read",
        "getattr(value, name)",
        "SDK raw field; strict primitive adapters validate before concrete projection.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/messages.py",
        "sdk_int",
        "sdk-field-read",
        "getattr(value, name)",
        "SDK raw field; strict primitive adapters validate before concrete projection.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/messages.py",
        "sdk_float",
        "sdk-field-read",
        "getattr(value, name)",
        "SDK raw field; strict primitive adapters validate before concrete projection.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/ros_runtime.py",
        "RosMappingBackend.request",
        "broad-interface",
        "dict[str, object]",
        "//Compatible: legacy codec decodes before typed owner; real clients use typed methods.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/ros_runtime.py",
        "RosMappingBackend.request",
        "kwargs-interface",
        "fields: JsonValue",
        "//Compatible: legacy codec decodes before typed owner; real clients use typed methods.",
    ),
    Permission(
        "ros2/src/senior_mapping/senior_mapping/ros_runtime.py",
        "RosMappingBackend.request",
        "fixed-dict-validation",
        "BACKEND_REQUEST.validate_python({'v': 1, 'type': kind, **fields}, extra='ignore')",
        "//Compatible: legacy codec decodes before typed owner; real clients use typed methods.",
    ),
    Permission(
        "ros2/src/senior_motion_control/senior_motion_control/report_projection.py",
        "StatusReport",
        "dynamic-json-field",
        "values: JsonObject",
        "Existing diagnostic counters, trace and timing extension; not MotionRuntimeState.",
    ),
    Permission(
        "vehicle_core/control_messages.py",
        "SafetyRequest.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/control_messages.py",
        "ManualRequest.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/control_messages.py",
        "ManualAuthority.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/ipc_models.py",
        "IpcSuccess.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/ipc_models.py",
        "IpcFailure.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/map_messages.py",
        "RasterRequest.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/map_messages.py",
        "VersionedManifestReply.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/process_resources.py",
        "LatestSnapshot.take",
        "cast",
        "cast(SnapshotT, pickle.loads(payload))",
        "Same-owner pickle codec; put/publish and generic slot checked separately.",
    ),
    Permission(
        "vehicle_core/state_messages.py",
        "StateRequest.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
    Permission(
        "vehicle_core/state_messages.py",
        "StateReply.serialize",
        "broad-interface",
        "dict[str, object]",
        "Serializer output only; fixed business constructors remain typed.",
    ),
)


class Audit(ast.NodeVisitor):
    def __init__(self, path: str, scopes: tuple[str, ...] = ()) -> None:
        self.path = path
        self.scopes = scopes
        self.stack: list[str] = []
        self.findings: list[Finding] = []
        self.any_names = {"Any"}
        self.cast_names = {"cast"}
        self.typing_modules = {"typing"}
        self.function_depth = 0
        self.seen_scopes: set[str] = set()

    def emit(self, operation: str, node: ast.AST) -> None:
        function = ".".join(self.stack) or "<module>"
        if self.scopes and not any(
            function == scope or function.startswith(scope + ".") for scope in self.scopes
        ):
            return
        self.findings.append(
            Finding(self.path, function, operation, ast.unparse(node), node.lineno)
        )

    def visit_ImportFrom(self, node: ast.ImportFrom) -> None:
        if node.module == "typing":
            for alias in node.names:
                if alias.name == "Any":
                    self.any_names.add(alias.asname or alias.name)
                if alias.name == "cast":
                    self.cast_names.add(alias.asname or alias.name)

    def visit_Import(self, node: ast.Import) -> None:
        for alias in node.names:
            if alias.name == "typing":
                self.typing_modules.add(alias.asname or alias.name)

    def visit_ClassDef(self, node: ast.ClassDef) -> None:
        self.stack.append(node.name)
        self.generic_visit(node)
        self.stack.pop()

    def annotation(self, node: ast.AST | None, *, public: bool = False) -> None:
        if node is None:
            return
        for part in ast.walk(node):
            if (
                isinstance(part, ast.Name)
                and part.id in self.any_names
                or isinstance(part, ast.Attribute)
                and part.attr == "Any"
            ):
                self.emit("Any", part)
        if public and re.search(
            r"(?:dict|Mapping)\[str, (?:object|JsonValue|Any)\]", ast.unparse(node)
        ):
            self.emit("broad-interface", node)

    def visit_FunctionDef(self, node: ast.FunctionDef | ast.AsyncFunctionDef) -> None:
        self.stack.append(node.name)
        self.function_depth += 1
        self.seen_scopes.add(".".join(self.stack))
        for arg in (*node.args.posonlyargs, *node.args.args, *node.args.kwonlyargs):
            self.annotation(arg.annotation, public=True)
        self.annotation(node.returns, public=True)
        if node.args.kwarg is not None:
            self.emit("kwargs-interface", node.args.kwarg)
            self.annotation(node.args.kwarg.annotation)
        for statement in node.body:
            self.visit(statement)
        self.function_depth -= 1
        self.stack.pop()

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_AnnAssign(self, node: ast.AnnAssign) -> None:
        self.annotation(node.annotation, public=bool(self.stack) and not self.function_depth)
        if self.stack and not self.function_depth and ast.unparse(node.annotation) == "JsonObject":
            self.emit("dynamic-json-field", node)
        if node.value is not None:
            self.visit(node.value)

    def visit_Call(self, node: ast.Call) -> None:
        name = node.func.attr if isinstance(node.func, ast.Attribute) else ""
        if self.path.endswith("senior_mapping/messages.py") and isinstance(node.func, ast.Name):
            if node.func.id == "getattr":
                self.emit("sdk-field-read", node)
        if isinstance(node.func, ast.Name) and node.func.id in self.cast_names:
            self.emit("cast", node)
        elif (
            isinstance(node.func, ast.Attribute)
            and node.func.attr == "cast"
            and isinstance(node.func.value, ast.Name)
            and node.func.value.id in self.typing_modules
        ):
            self.emit("cast", node)
        if name == "model_construct":
            self.emit("model_construct", node)
        if name == "model_copy" and any(arg.arg == "update" for arg in node.keywords):
            self.emit("model_copy.update", node)
        if name in {"model_validate", "validate_python"} and node.args:
            if isinstance(node.args[0], ast.Dict):
                self.emit("fixed-dict-validation", node)
        for keyword in node.keywords:
            if keyword.arg is None:
                self.emit("kwargs-construction", node)
        self.generic_visit(node)

    def visit_Dict(self, node: ast.Dict) -> None:
        for key, value in zip(node.keys, node.values, strict=True):
            if key is None and any(
                isinstance(part, ast.Call)
                and (
                    isinstance(part.func, ast.Attribute)
                    and part.func.attr == "model_dump"
                    or isinstance(part.func, ast.Name)
                    and part.func.id == "asdict"
                )
                for part in ast.walk(value)
            ):
                self.emit("dump-expansion", node)
        self.generic_visit(node)


def inspect(path: Path, relative: str, scopes: tuple[str, ...] = ()) -> list[Finding]:
    source = path.read_text()
    tree = ast.parse(source, filename=str(path))
    sdk_lines = sdk_node_exception_lines(tree, source, relative)
    audit = Audit(relative, scopes)
    audit.visit(tree)
    missing = set(scopes) - audit.seen_scopes
    if missing:
        raise RuntimeError(f"stale boundary scopes in {relative}: {sorted(missing)}")
    for number, line in enumerate(source.splitlines(), 1):
        if re.search(r"#\s*type:\s*ignore", line):
            if number in sdk_lines:
                continue
            # Also report explicit ignores outside an annotation.
            audit.findings.append(
                Finding(relative, "<module>", "type-ignore", line.strip(), number)
            )
    return audit.findings


def check(root: Path) -> int:
    # All three inheritance licenses are checked even outside message audit scopes.
    for relative in SDK_NODE_BASE_EXCEPTIONS:
        source = (root / relative).read_text()
        permitted_lines = sdk_node_exception_lines(ast.parse(source), source, relative)
        for number, line in enumerate(source.splitlines(), 1):
            if re.search(r"#\s*type:\s*ignore", line) and number not in permitted_lines:
                raise RuntimeError(f"unapproved SDK-file type ignore: {relative}:{number}")
    paths = set(TARGETS) | set(SCOPES)
    paths.update(
        str(path.relative_to(root))
        for path in (root / "contracts/src/senior_contracts").glob("*.py")
    )
    paths.update(
        str(path.relative_to(root)) for path in (root / "vehicle_core").glob("*messages.py")
    )
    paths.add("vehicle_core/ipc_models.py")
    findings = [
        finding
        for path in sorted(paths)
        for finding in inspect(root / path, path, SCOPES.get(path, ()))
    ]
    observed: Counter[Permission] = Counter()
    errors: list[str] = []
    for finding in findings:
        matches = [
            permission
            for permission in PERMISSIONS
            if (permission.path, permission.function, permission.operation, permission.anchor)
            == (finding.path, finding.function, finding.operation, finding.anchor)
        ]
        if len(matches) != 1:
            errors.append(
                f"{finding.path}:{finding.line}: {finding.function}: "
                f"{finding.operation}: {finding.anchor}"
            )
        else:
            observed[matches[0]] += 1
    for permission in PERMISSIONS:
        if observed[permission] != permission.count:
            errors.append(
                f"stale/changed permission: {permission}; observed={observed[permission]}"
            )
    for error in errors:
        print(error)
    print(
        f"boundary audit: {len(paths)} files; {len(findings)} operation candidates; "
        f"{len(errors)} errors"
    )
    print("Supplemental syntax audit only; strict mypy and real SDK checks remain required.")
    return int(bool(errors))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    return check(parser.parse_args().root.resolve())


if __name__ == "__main__":
    raise SystemExit(main())
