#!/usr/bin/env python3
"""Validate the pinned scenario schema and expected dispositions."""
from __future__ import annotations
import json
import pathlib
import sys
from jsonschema import Draft202012Validator
from capability_composition import evaluate_case
from test_capability_composition import CASES, materialize

ROOT = pathlib.Path(__file__).parent
SCHEMA = json.loads((ROOT / "benchmark_schema.json").read_text())
INPUT_SCHEMA = json.loads((ROOT / "composition_input_schema.json").read_text())
validator = Draft202012Validator(SCHEMA)
input_validator = Draft202012Validator(INPUT_SCHEMA)
errors = []
seen = set()
for case in CASES:
    errors.extend(f"{case.get('case_id')}: {e.message}" for e in validator.iter_errors(case))
    materialized = materialize(case)
    errors.extend(f"{case.get('case_id')} input: {e.message}" for e in input_validator.iter_errors(materialized))
    case_id = case.get("case_id")
    if case_id in seen:
        errors.append(f"duplicate case_id: {case_id}")
    seen.add(case_id)
    actual = evaluate_case(materialized).disposition.value
    if actual != case.get("expected"):
        errors.append(f"{case_id}: expected {case.get('expected')}, got {actual}")
if errors:
    print("FAIL: capability composition fixture audit")
    for error in errors:
        print(f" - {error}")
    sys.exit(1)
print(f"PASS: {len(CASES)} scenario schemas + materialized input schemas; all expected dispositions matched")
