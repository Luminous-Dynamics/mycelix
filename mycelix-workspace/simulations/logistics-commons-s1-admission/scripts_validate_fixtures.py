#!/usr/bin/env python3
"""Validate S1 JSON fixtures against the committed JSON Schema."""
import json
import pathlib
import sys
from jsonschema import Draft202012Validator

ROOT = pathlib.Path(__file__).resolve().parent
schema = json.loads((ROOT / "schemas/symtropy-transport-proposal-v0.1.schema.json").read_text())
Draft202012Validator.check_schema(schema)
validator = Draft202012Validator(schema)
fixtures = sorted((ROOT / "fixtures").glob("*.json"))
if not fixtures:
    raise SystemExit("no JSON fixtures found")
for path in fixtures:
    instance = json.loads(path.read_text())
    errors = sorted(validator.iter_errors(instance), key=lambda e: list(e.path))
    if errors:
        for error in errors:
            print(f"{path.name}: {'/'.join(map(str, error.path))}: {error.message}", file=sys.stderr)
        raise SystemExit(1)
    print(f"PASS {path.name}")
