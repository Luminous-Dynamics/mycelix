from __future__ import annotations
import json
from pathlib import Path
from jsonschema import Draft202012Validator
root = Path(__file__).resolve().parents[1]
schema_paths = ["schemas/measurement_package.schema.json", "schemas/adjudication.schema.json", "schemas/panel.schema.json", "obligations/sa_water_obligations.schema.json"]
for rel in schema_paths:
    schema = json.loads((root / rel).read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    print("SCHEMA_META_PASS", rel)
panel = json.loads((root / "fixtures/panel.json").read_text(encoding="utf-8"))
Draft202012Validator(json.loads((root / "schemas/panel.schema.json").read_text(encoding="utf-8"))).validate(panel)
print("PANEL_ENVELOPE_PASS")
Draft202012Validator(json.loads((root / "schemas/measurement_package.schema.json").read_text(encoding="utf-8"))).validate(panel["cases"][0])
print("BASE_PACKAGE_SCHEMA_PASS")
results = json.loads((root / "receipts/results.json").read_text(encoding="utf-8"))
output_validator = Draft202012Validator(json.loads((root / "schemas/adjudication.schema.json").read_text(encoding="utf-8")))
for item in results: output_validator.validate(item)
assert all(item["w3_admitted"] is False for item in results)
print("ALL_OUTPUT_SCHEMA_PASS", len(results))
obligations = json.loads((root / "obligations/sa_water_obligations_v0.2.json").read_text(encoding="utf-8"))
obligation_schema = json.loads((root / "obligations/sa_water_obligations.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(obligation_schema).validate(obligations)
ids = [item["obligation_id"] for item in obligations["obligations"]]
assert len(ids) == 33 and len(ids) == len(set(ids))
print("OBLIGATION_PROFILE_SCHEMA_PASS", len(ids), "version", obligations["profile_id"])
