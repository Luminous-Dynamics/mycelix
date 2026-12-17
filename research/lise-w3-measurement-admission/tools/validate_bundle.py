from __future__ import annotations
import json
from pathlib import Path
from jsonschema import Draft202012Validator, FormatChecker
root = Path(__file__).resolve().parents[1]
schema_paths = ["schemas/measurement_package.schema.json", "schemas/adjudication.schema.json", "schemas/panel.schema.json", "obligations/sa_water_obligations.schema.json", "global/schemas/scheduled_window_availability_input_v0.1.schema.json", "global/schemas/jmp_w5_household_sufficiency_input_v0.1.schema.json"]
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
obligations = json.loads((root / "obligations/sa_water_obligations_v0.3.json").read_text(encoding="utf-8"))
obligation_schema = json.loads((root / "obligations/sa_water_obligations.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(obligation_schema).validate(obligations)
ids = [item["obligation_id"] for item in obligations["obligations"]]
assert len(ids) == 50 and len(ids) == len(set(ids))
clauses = {item["obligation_id"]: item["clause"] for item in obligations["obligations"]}
expected_clause_refs = {
    "SA-WATER-BASIC-VOLUME-2025": "2(2)(b)",
    "SA-WATER-BASIC-FLOW-2025": "2(2)(b)(i)",
    "SA-WATER-BASIC-AVAILABILITY-2025": "2(2)(b)(ii)",
    "SA-WATER-MAX-INTERRUPTION-2025": "2(2)(b)(iii)",
    "SA-WATER-DRINKING-QUALITY-2025": "2(2)(c)",
    "SA-WATER-NRW-KPI-2025": "16(8)(a)",
    "SA-WATER-LOSSES-KPI-2025": "16(8)(b)",
    "SA-WATER-ILI-KPI-2025": "16(8)(c)",
    "SA-WATER-PCU-KPI-2025": "16(8)(d)",
    "SA-REG3-INTERIM-NEW-SETTLEMENT-90D": "Regulation 3(2)",
    "SA-REG3-COMMUNAL-STANDPIPE-200M": "Regulation 3(5)(a)",
    "SA-REG4-ALTERNATIVE-SUPPLY-15L": "Regulation 4(1)",
    "SA-REG5-WATER-SAFETY-PLAN-EACH-SYSTEM": "Regulation 5(2)",
    "SA-REG5-HEALTH-RISK-INCIDENT-12H": "Regulation 5(8)(a)-(c)",
}
for obligation_id, clause in expected_clause_refs.items():
    assert clauses.get(obligation_id) == clause, (obligation_id, clauses.get(obligation_id), clause)
assert obligations["profile_id"] == "SA-WATER-SERVICE-OBLIGATIONS-2025-v0.3"
print("OBLIGATION_PROFILE_SCHEMA_PASS", len(ids), "version", obligations["profile_id"])
print("OBLIGATION_CLAUSE_CROSSWALK_PASS", len(expected_clause_refs))
from src.obligation_metrics import evaluator_support
support = [evaluator_support(item["metric"]) for item in obligations["obligations"]]
assert all(item["status"] in {"SUPPORTED_NOT_EVALUATED", "UNSUPPORTED"} for item in support)
print("OBLIGATION_EVALUATOR_SUPPORT_CLASSIFICATION_PASS", len(support))

availability_schema = json.loads((root / "global/schemas/scheduled_window_availability_input_v0.1.schema.json").read_text(encoding="utf-8"))
availability_example = json.loads((root / "global/examples/scheduled_window_availability_input_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(availability_schema, format_checker=FormatChecker()).validate(availability_example)
print("GLOBAL_AVAILABILITY_INPUT_SCHEMA_PASS")

w5_schema = json.loads((root / "global/schemas/jmp_w5_household_sufficiency_input_v0.1.schema.json").read_text(encoding="utf-8"))
w5_example = json.loads((root / "global/examples/jmp_w5_household_sufficiency_input_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(w5_schema, format_checker=FormatChecker()).validate(w5_example)
print("JMP_W5_HOUSEHOLD_INPUT_SCHEMA_PASS")

