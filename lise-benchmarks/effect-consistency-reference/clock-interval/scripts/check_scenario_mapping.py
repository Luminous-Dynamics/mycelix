#!/usr/bin/env python3
"""Fail if frozen clock-interval benchmark targets no longer map to tests."""
import ast
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
manifest = json.loads((root / "benchmarks" / "scenarios.v1.json").read_text())
tests = set()
for path in (root / "tests").glob("test_*.py"):
    tree = ast.parse(path.read_text())
    tests |= {
        node.name for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name.startswith("test_")
    }
refs = {row["test_ref"] for row in manifest["scenarios"]}
assert manifest["schema"] == "LISE-CLOCK-INTERVAL-SCENARIOS-1"
assert len(refs) == manifest["scenario_count"] == len(manifest["scenarios"])
assert refs <= tests, sorted(refs - tests)
print(f"PASS: {len(refs)} frozen scenario targets map to test methods")
