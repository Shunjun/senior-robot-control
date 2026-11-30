"""JSON belongs at parsing/extension boundaries, never at fixed DTO constructors."""

from typing import TypeAlias

from pydantic import JsonValue as JsonValue

JsonObject: TypeAlias = dict[str, JsonValue]


def serialized_object(value: object) -> dict[str, object]:
    """Narrow Pydantic's third-party wrap serializer result locally.

    This is an output adapter, not a way for fixed producers to construct DTOs.
    Values remain opaque because serializers only remove or rename keys.
    """
    if not isinstance(value, dict):
        raise TypeError("model serializer did not return an object")
    result: dict[str, object] = {}
    for key, item in value.items():
        if not isinstance(key, str):
            raise TypeError("model serializer returned a non-string key")
        result[key] = item
    return result
