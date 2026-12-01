"""Deterministic TypeScript projection of the registered wire DTOs.

Only the JSON Schema vocabulary currently used by contract_specs is supported.
Validation schemas retain fields hidden by wrap serializers; explicit registry
metadata describes their output aliases and conditional omissions.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
from dataclasses import asdict
from pathlib import Path

from senior_contracts.wire import contract_specs


class UnsupportedSchema(ValueError):
    pass


ANNOTATIONS = {
    "title",
    "description",
    "default",
    "examples",
    "discriminator",
    "minimum",
    "maximum",
    "exclusiveMinimum",
    "exclusiveMaximum",
    "multipleOf",
    "minLength",
    "maxLength",
    "pattern",
    "format",
    "minItems",
    "maxItems",
}
STRUCTURE = {
    "$defs",
    "$ref",
    "type",
    "const",
    "enum",
    "anyOf",
    "oneOf",
    "properties",
    "required",
    "additionalProperties",
    "items",
    "prefixItems",
}


class Emitter:
    def __init__(self) -> None:
        self.types: dict[str, str] = {}
        self.response_title: str | None = None
        self.active_refs: set[str] = set()

    def emit(self, schema, definitions, mode, omissions=(), aliases=(), hint="Value"):
        if not isinstance(schema, dict):
            raise UnsupportedSchema(f"{hint}: expected schema object")
        unsupported = schema.keys() - ANNOTATIONS - STRUCTURE
        if unsupported:
            raise UnsupportedSchema(f"{hint}: unsupported keywords {sorted(unsupported)}")
        if "$ref" in schema:
            ref = schema["$ref"]
            if not ref.startswith("#/$defs/"):
                raise UnsupportedSchema(f"{hint}: external reference {ref}")
            name = ref.removeprefix("#/$defs/")
            # The sole recursive alias is the explicit dynamic JSON extension type.
            if name == "JsonValue":
                return "JsonValue"
            if name in self.active_refs:
                raise UnsupportedSchema(f"{hint}: recursive model {name} is unsupported")
            self.active_refs.add(name)
            try:
                return self.emit(definitions[name], definitions, mode, omissions, aliases, name)
            finally:
                self.active_refs.remove(name)
        if "const" in schema:
            return json.dumps(schema["const"])
        if "enum" in schema:
            return " | ".join(json.dumps(value) for value in schema["enum"])
        for keyword in ("anyOf", "oneOf"):
            if keyword in schema:
                return " | ".join(
                    dict.fromkeys(
                        self.emit(item, definitions, mode, omissions, aliases, hint)
                        for item in schema[keyword]
                    )
                )
        kind = schema.get("type")
        if kind in {"string", "boolean", "null"}:
            return kind
        if kind in {"integer", "number"}:
            return "number"
        if kind == "array":
            child_omissions = tuple(
                (path[2:], when, exceptions)
                for path, when, exceptions in omissions
                if path.startswith("*.")
            )
            if "prefixItems" in schema:
                return (
                    "["
                    + ", ".join(
                        self.emit(item, definitions, mode) for item in schema["prefixItems"]
                    )
                    + "]"
                )
            if "items" not in schema:
                raise UnsupportedSchema(f"{hint}: untyped array")
            return (
                "("
                + self.emit(schema["items"], definitions, mode, child_omissions, aliases, hint)
                + ")[]"
            )
        if kind == "object":
            fields = []
            properties = schema.get("properties", {})
            request = properties.get("request_type", {})
            requests = [request["const"]] if "const" in request else request.get("enum", ())
            exceptions = {value for _, _, values in omissions for value in values}
            if (
                len(requests) > 1
                and exceptions.intersection(requests)
                and set(requests) - exceptions
            ):
                groups = [list(value for value in requests if value not in exceptions)]
                groups.extend([value] for value in requests if value in exceptions)
                return " | ".join(
                    self.emit(
                        {**schema, "properties": {**properties, "request_type": {"enum": group}}},
                        definitions,
                        mode,
                        omissions,
                        aliases,
                        hint,
                    )
                    for group in groups
                )
            omissions = tuple(
                item
                for item in omissions
                if not requests or not all(value in item[2] for value in requests)
            )
            required = set(schema.get("required", ()))
            for key, field in properties.items():
                direct = [when for path, when, _ in omissions if path == key]
                nullable = field.get("type") == "null" or any(
                    item.get("type") == "null" for item in field.get("anyOf", ())
                )
                direct = [when for when in direct if when != "none" or nullable]
                nested = tuple(
                    (path[len(key) + 1 :], when, exceptions)
                    for path, when, exceptions in omissions
                    if path.startswith(key + ".")
                )
                nested_aliases = tuple(
                    (path[len(key) + 1 :], alias)
                    for path, alias in aliases
                    if path.startswith(key + ".")
                )
                name = next((alias for path, alias in aliases if path == key), key)
                optional = key not in required if mode == "Input" else bool(direct)
                # Reuse each registry entry's success/failure metadata inside the
                # aggregate response, including nested serializers' omissions.
                value = (
                    "RequestResult | RequestFailure"
                    if mode == "Output"
                    and schema.get("title") == self.response_title
                    and key == "payload"
                    else self.emit(field, definitions, mode, nested, nested_aliases, key)
                )
                if mode == "Output" and "none" in direct:
                    value = (
                        " | ".join(part for part in value.split(" | ") if part != "null") or "never"
                    )
                fields.append(f"  {json.dumps(name)}{'?' if optional else ''}: {value};")
            extra = schema.get("additionalProperties", False)
            # Open bodies are explicit extension areas. An intersection preserves known
            # field checking while allowing JSON extensions without an unknown index.
            extension = ""
            if extra is True:
                raise UnsupportedSchema(f"{hint}: untyped additionalProperties")
            elif isinstance(extra, dict):
                wildcard = tuple(
                    (path[2:], when, exceptions)
                    for path, when, exceptions in omissions
                    if path.startswith("*.")
                )
                extension = (
                    " & { [key: string]: "
                    + self.emit(extra, definitions, mode, wildcard, aliases, hint)
                    + " }"
                )
            elif extra is not False:
                raise UnsupportedSchema(f"{hint}: unsupported additionalProperties")
            body = (
                "{\n" + "\n".join(fields) + "\n}" + extension
                if fields
                else (extension.removeprefix(" & ") or "Record<string, never>")
            )
            base = mode + schema.get("title", hint).replace("[", "_").replace("]", "").replace(
                ",", "_"
            ).replace(" ", "")
            if not re.fullmatch(r"[A-Za-z_$][\w$]*", base, flags=re.ASCII):
                raise UnsupportedSchema(f"{hint}: invalid TypeScript type name {base}")
            name = base
            if name in self.types and self.types[name] != body:
                name += "_" + hashlib.sha256(body.encode()).hexdigest()[:8]
            self.types[name] = body
            return name
        raise UnsupportedSchema(f"{hint}: unsupported structural schema {schema}")


def generate() -> str:
    emitter = Emitter()
    records = []
    specs = contract_specs()
    response = next(spec for spec in specs if spec.channel == "frame" and spec.name == "response")
    emitter.response_title = response.output_model.model_json_schema(mode="validation")["title"]
    source_records = []
    for spec in specs:
        source = asdict(spec)
        for field in ("input_model", "output_model", "success_model", "failure_model"):
            model = getattr(spec, field)
            source[field] = (
                None if model is None else model.model_json_schema(mode="validation", by_alias=True)
            )
        source_records.append(source)
        models = {}
        for root, model in (
            ("input", spec.input_model),
            ("output", spec.output_model),
            ("success", spec.success_model),
            ("failure", spec.failure_model),
        ):
            if model is None:
                models[root] = "null"
                continue
            schema = model.model_json_schema(mode="validation", by_alias=True)
            omissions = tuple(
                (item.path, item.when, item.unless_request_type)
                for item in spec.conditional_omissions
                if item.root == root and spec.name not in item.unless_request_type
            )
            aliases = (
                tuple((item.path, item.wire_name) for item in spec.aliases)
                if root == "output"
                else ()
            )
            models[root] = emitter.emit(
                schema,
                schema.get("$defs", {}),
                "Input" if root == "input" else "Output",
                omissions,
                aliases,
                model.__name__,
            )
        records.append((spec, models))
    digest = hashlib.sha256(
        json.dumps(source_records, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()
    lines = [
        "// Generated by tools/export_message_contracts.py; do not edit.",
        f"// Source schema and metadata SHA256: {digest}",
        "export type JsonValue = null | boolean | number | string | JsonValue[] "
        "| { [key: string]: JsonValue };",
        "",
    ]
    lines.extend(f"export type {name} = {body};\n" for name, body in sorted(emitter.types.items()))
    for channel in ("frame", "heartbeat", "connection", "logs", "http"):
        lines.append(f"export interface {channel.title()}Contracts {{")
        for spec, models in records:
            if spec.channel == channel:
                lines.append(
                    f"  {json.dumps(spec.name)}: {{ "
                    + "; ".join(f"{root}: {value}" for root, value in models.items())
                    + " };"
                )
        lines.append("}\n")
    requests = [(s, m) for s, m in records if s.channel == "frame" and s.success_model is not None]

    def payload_schema(spec):
        schema = spec.input_model.model_json_schema(mode="validation")
        payload = schema["properties"]["payload"]
        return (
            schema["$defs"][payload["$ref"].removeprefix("#/$defs/")]
            if "$ref" in payload
            else payload
        )

    operations = [s.name for s, _ in requests if "body" in payload_schema(s).get("properties", {})]
    workspace = [
        s.name
        for s, _ in requests
        if "map_ref" in payload_schema(s).get("properties", {}) or s.name == "map.catalog"
    ]
    video = [s.name for s, _ in requests if s.name.startswith("video.")]
    simple = [
        s.name
        for s, _ in requests
        if s.name not in video
        and set(payload_schema(s).get("properties", {})) == {"authority_id", "gesture"}
    ]

    def choices(schema, definitions):
        if "$ref" in schema:
            return choices(definitions[schema["$ref"].removeprefix("#/$defs/")], definitions)
        if "enum" in schema:
            return schema["enum"]
        for child in schema.get("anyOf", ()):
            values = choices(child, definitions)
            if values:
                return values
        return []

    recovery_requests = [s for s, _ in requests if s.name.startswith("module.")]
    recovery_values = []
    if recovery_requests:
        status = next(s for s in recovery_requests if s.name == "module.status")
        schema = status.success_model.model_json_schema(mode="validation")
        definitions = schema.get("$defs", {})

        def dereference(node):
            while "$ref" in node:
                node = definitions[node["$ref"].removeprefix("#/$defs/")]
            return node

        data = dereference(schema["properties"]["data"])
        modules = dereference(data["properties"]["modules"])
        state = dereference(modules["items"])["properties"]
        for name, field in (
            ("RECOVERY_MODULES", "module_id"),
            ("RECOVERY_PHASES", "phase"),
            ("RECOVERY_BLOCKS", "restart_block_reason"),
        ):
            values = choices(state[field], definitions)
            if not values:
                raise UnsupportedSchema(f"module.status: missing canonical enum {field}")
            recovery_values.append((name, values))
    recovery_values.append(("RECOVERY_REQUEST_TYPES", [s.name for s in recovery_requests]))
    for name, values in recovery_values:
        lines.append(f"export const {name} = " + json.dumps(values) + " as const;")

    failure = requests[0][0].failure_model.model_json_schema(mode="validation")
    success = requests[0][0].success_model.model_json_schema(mode="validation")
    envelope = requests[0][0].input_model.model_json_schema(mode="validation")
    snapshot = next(s for s in specs if s.name == "snapshot")
    for name, values in (
        ("REQUEST_TYPES", [s.name for s, _ in requests]),
        ("RESPONSE_REQUEST_TYPES", [s.name for s, _ in requests]),
        ("OPERATION_REQUEST_TYPES", operations),
        ("WORKSPACE_REQUEST_TYPES", workspace),
        ("SIMPLE_REQUEST_TYPES", simple),
        ("VIDEO_SIGNAL_TYPES", video),
        ("ERROR_CODES", choices(failure["properties"]["error"], failure.get("$defs", {}))),
        ("RESPONSE_STATUSES", choices(success["properties"]["status"], success.get("$defs", {}))),
        (
            "ENVELOPE_FIELDS",
            [
                key
                for key in envelope["properties"]
                if key not in {"type", "payload", "controller_generation"}
            ],
        ),
        ("SNAPSHOT_FIELDS", list(payload_schema(snapshot)["properties"])),
    ):
        lines.append(f"export const {name} = " + json.dumps(values) + " as const;")
    lines.append("export interface RequestPayloads {")
    lines.extend(f'  {json.dumps(s.name)}: {m["input"]}["payload"];' for s, m in requests)
    lines.append("}\nexport interface RequestResults {")
    lines.extend(f"  {json.dumps(s.name)}: {m['success']};" for s, m in requests)
    lines.append("}\nexport interface RequestFailures {")
    lines.extend(
        f"  {json.dumps(s.name)}: Omit<{m['failure']}, 'request_type'> "
        f"& {{ request_type: {json.dumps(s.name)} }};"
        for s, m in requests
    )
    lines.extend(
        [
            "}",
            "export type RequestKind = keyof RequestPayloads;",
            "export type RequestArgs = { [K in RequestKind]: [type: K, "
            "payload: RequestPayloads[K], requestId?: string | undefined] }[RequestKind];",
            "export type RequestResult = RequestResults[RequestKind];",
            "export type RequestFailure = RequestFailures[RequestKind];",
            "export type InputFor<K extends keyof FrameContracts> = FrameContracts[K]['input'];",
            "export type OutputFor<K extends keyof FrameContracts> = FrameContracts[K]['output'];",
            "export const FRAME_TYPES = "
            + json.dumps([s.name for s, _ in records if s.channel == "frame"])
            + " as const;",
            "export const CONTRACT_NAMES = "
            + json.dumps([s.name for s, _ in records])
            + " as const;",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "web/src/api/generated/messages.ts",
    )
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    content = generate()
    if args.check:
        if not args.output.exists() or args.output.read_text() != content:
            print(f"Generated message contracts are stale: {args.output}")
            return 1
        print(
            f"Message contracts match {len(contract_specs())} source specifications: {args.output}"
        )
    else:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(content)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
