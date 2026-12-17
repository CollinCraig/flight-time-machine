"""Check a Flight Review document or replay against its JSON Schema, with no third-party package.

The schemas in ``schema/`` use a small subset of JSON Schema 2020-12. This validator handles
exactly that subset and refuses any other keyword, so a schema edit that it cannot check fails
loudly instead of passing everything. The TypeScript reader in ``contract/flight-review.ts`` at
the repository root implements the same subset over the same files.
"""
from __future__ import annotations

import json
import math
import re
from functools import lru_cache
from importlib import resources

ANNOTATIONS = {"$schema", "$id", "title", "description", "$defs"}
KEYWORDS = {"type", "const", "enum", "properties", "required", "additionalProperties", "propertyNames", "items",
            "minItems", "maxItems", "minimum", "exclusiveMinimum", "pattern", "oneOf", "$ref"}
SCHEMAS = {"review": "flight_review.schema.json", "replay": "replay.schema.json"}


@lru_cache(maxsize=None)
def load_schema(kind: str) -> dict:
    """The packaged schema for ``review`` or ``replay``."""
    if kind not in SCHEMAS:
        raise ValueError(f"unknown schema {kind!r}: expected one of {sorted(SCHEMAS)}")
    text = resources.files(__package__).joinpath("schema", SCHEMAS[kind]).read_text(encoding="utf-8")
    return json.loads(text)


def _type_ok(value, name: str) -> bool:
    if name == "null":
        return value is None
    if name == "boolean":
        return isinstance(value, bool)
    if name == "integer":
        return isinstance(value, int) and not isinstance(value, bool)
    if name == "number":
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    if name == "string":
        return isinstance(value, str)
    if name == "array":
        return isinstance(value, list)
    if name == "object":
        return isinstance(value, dict)
    raise ValueError(f"schema uses an unsupported type {name!r}")


def _resolve(root: dict, ref: str) -> dict:
    if not ref.startswith("#/"):
        raise ValueError(f"schema reference {ref!r} is not local")
    node = root
    for part in ref[2:].split("/"):
        node = node[part]
    return node


def _check(value, schema: dict, root: dict, path: str, errors: list[str]) -> None:
    unknown = set(schema) - KEYWORDS - ANNOTATIONS
    if unknown:
        raise ValueError(f"schema at {path} uses keywords this validator does not check: {sorted(unknown)}")
    if "$ref" in schema:
        _check(value, _resolve(root, schema["$ref"]), root, path, errors)
    if "type" in schema:
        names = schema["type"] if isinstance(schema["type"], list) else [schema["type"]]
        if not any(_type_ok(value, name) for name in names):
            errors.append(f"{path}: expected {' or '.join(names)}, got {type(value).__name__}")
            return
    if "const" in schema and value != schema["const"]:
        errors.append(f"{path}: expected {schema['const']!r}, got {value!r}")
    if "enum" in schema and not any(value == option and type(value) is type(option) for option in schema["enum"]):
        errors.append(f"{path}: {value!r} is not one of {schema['enum']}")
    if "oneOf" in schema:
        matches = 0
        for option in schema["oneOf"]:
            trial: list[str] = []
            _check(value, option, root, path, trial)
            matches += not trial
        if matches != 1:
            errors.append(f"{path}: matches {matches} of the allowed shapes, expected exactly one")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{path}: {value} is below the minimum {schema['minimum']}")
        if "exclusiveMinimum" in schema and value <= schema["exclusiveMinimum"]:
            errors.append(f"{path}: {value} must be above {schema['exclusiveMinimum']}")
    if isinstance(value, str) and "pattern" in schema and not re.search(schema["pattern"], value):
        errors.append(f"{path}: {value!r} does not match {schema['pattern']}")
    if isinstance(value, list):
        if "minItems" in schema and len(value) < schema["minItems"]:
            errors.append(f"{path}: {len(value)} items, at least {schema['minItems']} needed")
        if "maxItems" in schema and len(value) > schema["maxItems"]:
            errors.append(f"{path}: {len(value)} items, at most {schema['maxItems']} allowed")
        if "items" in schema:
            for i, item in enumerate(value):
                _check(item, schema["items"], root, f"{path}[{i}]", errors)
    if isinstance(value, dict):
        for key in schema.get("required", ()):
            if key not in value:
                errors.append(f"{path}: missing required key {key!r}")
        properties = schema.get("properties", {})
        extra = schema.get("additionalProperties", True)
        for key, item in value.items():
            if "propertyNames" in schema:
                _check(key, schema["propertyNames"], root, f"{path} key {key!r}", errors)
            if key in properties:
                _check(item, properties[key], root, f"{path}.{key}", errors)
            elif extra is False:
                errors.append(f"{path}: unexpected key {key!r}")
            elif isinstance(extra, dict):
                _check(item, extra, root, f"{path}.{key}", errors)


def errors(document, kind: str = "review") -> list[str]:
    """Every way ``document`` breaks its schema. An empty list means it conforms."""
    root = load_schema(kind)
    found: list[str] = []
    _check(document, root, root, "$", found)
    return found


def validate(document, kind: str = "review") -> None:
    """Raise ValueError listing the first problems when ``document`` does not conform."""
    found = errors(document, kind)
    if found:
        more = f" (and {len(found) - 5} more)" if len(found) > 5 else ""
        raise ValueError(f"not a valid {kind} document: " + "; ".join(found[:5]) + more)
