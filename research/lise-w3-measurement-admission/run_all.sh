#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 tools.py
python3 -m unittest discover -s tests -v
python3 -m src.admission fixtures/panel.json receipts/results.json
python3 - <<'PY'
import json
from pathlib import Path
from jsonschema import Draft202012Validator
root = Path(".")
for rel in (
    "schemas/measurement_package.schema.json",
    "schemas/adjudication.schema.json",
    "schemas/panel.schema.json",
):
    Draft202012Validator.check_schema(json.loads((root / rel).read_text(encoding="utf-8")))
    print("SCHEMA_META_PASS", rel)
panel = json.loads((root / "fixtures/panel.json").read_text(encoding="utf-8"))
Draft202012Validator(json.loads((root / "schemas/panel.schema.json").read_text(encoding="utf-8"))).validate(panel)
Draft202012Validator(json.loads((root / "schemas/measurement_package.schema.json").read_text(encoding="utf-8"))).validate(panel["cases"][0])
results = json.loads((root / "receipts/results.json").read_text(encoding="utf-8"))
validator = Draft202012Validator(json.loads((root / "schemas/adjudication.schema.json").read_text(encoding="utf-8")))
for item in results:
    validator.validate(item)
assert all(item["w3_admitted"] is False for item in results)
print("ALL_OUTPUT_SCHEMA_PASS", len(results))
PY
