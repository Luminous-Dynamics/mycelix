from __future__ import annotations
import json
import hashlib
from pathlib import Path
from jsonschema import Draft202012Validator, FormatChecker
root = Path(__file__).resolve().parents[1]
schema_paths = ["global/schemas/drinking_water_sampling_plan_v0.1.schema.json", "global/schemas/drinking_water_sampling_plan_profile_v0.1.schema.json", "schemas/measurement_package.schema.json", "schemas/adjudication.schema.json", "schemas/panel.schema.json", "obligations/sa_water_obligations.schema.json", "global/schemas/scheduled_window_availability_input_v0.1.schema.json", "global/schemas/jmp_w5_household_sufficiency_input_v0.1.schema.json", "global/schemas/jmp_source_crosswalk_v0.1.schema.json", "global/schemas/jmp_w5_response_mapping_v0.1.schema.json", "global/schemas/jmp_expanded_response_mapping_v0.1.schema.json", "global/schemas/jmp_expanded_household_water_input_v0.1.schema.json", "global/schemas/complex_survey_design_profile_v0.1.schema.json"]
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

source_crosswalk = json.loads((root / "global/jmp_drinking_water_source_crosswalk_v0.1.json").read_text(encoding="utf-8"))
source_crosswalk_schema = json.loads((root / "global/schemas/jmp_source_crosswalk_v0.1.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(source_crosswalk_schema, format_checker=FormatChecker()).validate(source_crosswalk)
source_codes = [item["code"] for item in source_crosswalk["source_codes"]]
assert len(source_codes) == len(set(source_codes))
assert {item["code"] for item in source_crosswalk["source_codes"] if item["classification"] == "IMPROVED"} == set(source_crosswalk["classes"]["IMPROVED"]["codes"])
assert any(item["code"] == "96" and item["classification"] == "REVIEW_REQUIRED" for item in source_crosswalk["source_codes"])
print("JMP_SOURCE_CROSSWALK_SCHEMA_AND_CODE_MAP_PASS", len(source_codes))

w5_mapping = json.loads((root / "global/jmp_w5_response_mapping_v0.1.json").read_text(encoding="utf-8"))
w5_mapping_schema = json.loads((root / "global/schemas/jmp_w5_response_mapping_v0.1.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(w5_mapping_schema, format_checker=FormatChecker()).validate(w5_mapping)
assert len({item["normalized"] for item in w5_mapping["responses"]}) == len(w5_mapping["responses"])
print("JMP_W5_RESPONSE_MAPPING_SCHEMA_PASS", len(w5_mapping["responses"]))

def sha256_bytes(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

example_source_digest = sha256_bytes(root / "global/jmp_drinking_water_source_crosswalk_v0.1.json")
example_response_digest = sha256_bytes(root / "global/jmp_w5_response_mapping_v0.1.json")
assert w5_example["source_classification_binding"]["profile_id"] == source_crosswalk["profile_id"]
assert w5_example["source_classification_binding"]["profile_sha256"] == example_source_digest
assert w5_example["response_mapping_binding"]["profile_id"] == w5_mapping["profile_id"]
assert w5_example["response_mapping_binding"]["profile_sha256"] == example_response_digest
print("JMP_W5_EXACT_PROFILE_DIGEST_BINDINGS_PASS")

expanded_mapping = json.loads((root / "global/jmp_expanded_response_mapping_v0.1.json").read_text(encoding="utf-8"))
expanded_mapping_schema = json.loads((root / "global/schemas/jmp_expanded_response_mapping_v0.1.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(expanded_mapping_schema, format_checker=FormatChecker()).validate(expanded_mapping)
assert expanded_mapping["profile_id"] == "JMP-EXPANDED-DRINKING-WATER-RESPONSE-MAPPING-v0.1"
assert expanded_mapping["questions"]["XW6"]["select_one"] is True
assert expanded_mapping["questions"]["XW7"]["applicability"] == "SURVEY_INSTRUMENT_MAPPING_REQUIRED"
assert expanded_mapping["questions"]["XW9"]["storage_reference_period"] == ["WEEK", "MONTH"]
print("JMP_EXPANDED_RESPONSE_MAPPING_SCHEMA_PASS")

expanded_input_schema = json.loads((root / "global/schemas/jmp_expanded_household_water_input_v0.1.schema.json").read_text(encoding="utf-8"))
expanded_example = json.loads((root / "global/examples/jmp_expanded_household_water_input_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(expanded_input_schema, format_checker=FormatChecker()).validate(expanded_example)
print("JMP_EXPANDED_HOUSEHOLD_INPUT_SCHEMA_PASS")

expanded_mapping_digest = sha256_bytes(root / "global/jmp_expanded_response_mapping_v0.1.json")
assert expanded_example["source_classification_binding"]["profile_id"] == source_crosswalk["profile_id"]
assert expanded_example["source_classification_binding"]["profile_sha256"] == example_source_digest
assert expanded_example["response_mapping_binding"]["profile_id"] == expanded_mapping["profile_id"]
assert expanded_example["response_mapping_binding"]["profile_sha256"] == expanded_mapping_digest
assert expanded_example["response_mapping_binding"]["xw5_scale"] == expanded_mapping["xw5_scale"]
assert expanded_example["response_mapping_binding"]["storage_reference_period"] == expanded_mapping["storage_reference_period"]
source_by_code = {item["code"]: item["classification"] for item in source_crosswalk["source_codes"]}
for household in expanded_example["expected_households"]:
    assert household["availability_source_code"] in source_by_code
    assert household["source_classification"] == source_by_code[household["availability_source_code"]]
print("JMP_EXPANDED_EXACT_PROFILE_BINDINGS_AND_SOURCE_CROSSWALK_PASS", len(expanded_example["expected_households"]))




survey_design_schema = json.loads((root / "global/schemas/complex_survey_design_profile_v0.1.schema.json").read_text(encoding="utf-8"))
survey_design_example = json.loads((root / "global/examples/complex_survey_design_profile_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(survey_design_schema, format_checker=FormatChecker()).validate(survey_design_example)
assert survey_design_example["variance_method"] == "NOT_ESTIMATED"
assert survey_design_example["claim_ceiling"] == "SURVEY_DESIGN_DECLARATION_ONLY_UNTIL_ORACLE_VALIDATED"
assert len(survey_design_example["stages"]) >= 1
assert survey_design_example.get("taylor_options") is None
assert survey_design_example.get("replicate_weight_spec") is None
print("COMPLEX_SURVEY_DESIGN_PROFILE_SCHEMA_PASS")

w3w4_mapping = json.loads((root / "global/jmp_w3_w4_accessibility_mapping_v0.1.json").read_text(encoding="utf-8"))
w3w4_mapping_schema = json.loads((root / "global/schemas/jmp_w3_w4_accessibility_mapping_v0.1.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(w3w4_mapping_schema, format_checker=FormatChecker()).validate(w3w4_mapping)
w3w4_paths = w3w4_mapping["source_code_paths"]
w3w4_keys = [(item["source_question"], item["code"]) for item in w3w4_paths]
assert len(w3w4_keys) == len(set(w3w4_keys))
assert len(w3w4_paths) == 34
assert w3w4_mapping["w4_max_minutes"] == w3w4_mapping["w4"]["responses"]["numeric_minutes"]["maximum"]
w3w4_flow = {(item["source_question"], item["code"]): item["flow"] for item in w3w4_paths}
assert w3w4_flow[("W1", "13")] == "ASK_W4_ONLY"
assert w3w4_flow[("W1", "14")] == "ASK_W4_ONLY"
assert w3w4_flow[("W2", "13")] == "ASK_W3_THEN_W4_IF_W3_ELSEWHERE"
assert w3w4_flow[("W2", "14")] == "ASK_W3_THEN_W4_IF_W3_ELSEWHERE"
assert w3w4_flow[("W1", "81")] == "ROUTE_TO_W2_SECONDARY_SOURCE"
assert w3w4_flow[("W1", "82")] == "ROUTE_TO_W2_SECONDARY_SOURCE"
assert w3w4_flow[("W2", "81")] == "SKIP_W3_W4_TO_W5"
assert w3w4_flow[("W2", "82")] == "SKIP_W3_W4_TO_W5"
print("JMP_W3_W4_SKIP_MAPPING_SCHEMA_PASS", len(w3w4_codes))

w3w4_input_schema = json.loads((root / "global/schemas/jmp_w3_w4_household_accessibility_input_v0.1.schema.json").read_text(encoding="utf-8"))
w3w4_example = json.loads((root / "global/examples/jmp_w3_w4_household_accessibility_input_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(w3w4_input_schema, format_checker=FormatChecker()).validate(w3w4_example)
w3w4_mapping_digest = sha256_bytes(root / "global/jmp_w3_w4_accessibility_mapping_v0.1.json")
assert w3w4_example["survey_design_binding"]["profile_id"] == survey_design_example["profile_id"]
assert w3w4_example["survey_design_binding"]["profile_sha256"] == survey_design_digest
assert w3w4_example["source_crosswalk_binding"]["profile_id"] == source_crosswalk["profile_id"]
assert w3w4_example["source_crosswalk_binding"]["profile_sha256"] == example_source_digest
assert w3w4_example["source_skip_mapping_binding"]["profile_id"] == w3w4_mapping["profile_id"]
assert w3w4_example["source_skip_mapping_binding"]["profile_sha256"] == w3w4_mapping_digest
assert w3w4_example["source_skip_mapping_binding"]["source_code_paths"] == w3w4_mapping["source_code_paths"]
assert len({(item["source_question"], item["code"]) for item in w3w4_example["source_skip_mapping_binding"]["source_code_paths"]}) == 34
assert w3w4_example["source_skip_mapping_binding"]["w4_max_minutes"] == w3w4_mapping["w4_max_minutes"]
assert w3w4_example["survey_round_id"] == survey_design_example["survey_round_id"]
for household in w3w4_example["expected_households"]:
    assert household["availability_source_code"] in source_by_code
    assert household["source_classification"] == source_by_code[household["availability_source_code"]]
    assert (household["availability_source_question"], household["availability_source_code"]) in w3w4_flow
print("JMP_W3_W4_EXACT_PROFILE_AND_SOURCE_BINDINGS_PASS", len(w3w4_example["expected_households"]))

w3w4_w2_example = json.loads((root / "global/examples/jmp_w3_w4_w2_secondary_household_accessibility_input_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(w3w4_input_schema, format_checker=FormatChecker()).validate(w3w4_w2_example)
assert w3w4_w2_example["survey_round_id"] == survey_design_example["survey_round_id"]
assert w3w4_w2_example["source_skip_mapping_binding"]["profile_id"] == w3w4_mapping["profile_id"]
assert w3w4_w2_example["source_skip_mapping_binding"]["profile_sha256"] == w3w4_mapping_digest
assert w3w4_w2_example["source_skip_mapping_binding"]["source_code_paths"] == w3w4_mapping["source_code_paths"]
assert all(item["availability_source_question"] == "W2" for item in w3w4_w2_example["expected_households"])
assert w3w4_flow[("W2", "14")] == "ASK_W3_THEN_W4_IF_W3_ELSEWHERE"
print("JMP_W3_W4_W2_SECONDARY_SOURCE_EXAMPLE_PASS", len(w3w4_w2_example["expected_households"]))

source_use_mapping = json.loads((root / "global/source_use_role_purpose_mapping_v0.1.json").read_text(encoding="utf-8"))
source_use_mapping_schema = json.loads((root / "global/schemas/source_use_role_purpose_mapping_v0.1.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(source_use_mapping_schema, format_checker=FormatChecker()).validate(source_use_mapping)
source_use_graph_schema = json.loads((root / "global/schemas/source_use_graph_v0.1.schema.json").read_text(encoding="utf-8"))
source_use_graph_example = json.loads((root / "global/examples/multi_source_household_water_use_graph_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(source_use_graph_schema, format_checker=FormatChecker()).validate(source_use_graph_example)
source_use_mapping_digest = sha256_bytes(root / "global/source_use_role_purpose_mapping_v0.1.json")
assert source_use_graph_example["source_use_mapping_binding"]["profile_id"] == source_use_mapping["profile_id"]
assert source_use_graph_example["source_use_mapping_binding"]["profile_sha256"] == source_use_mapping_digest
assert source_use_graph_example["survey_design_binding"]["profile_id"] == survey_design_example["profile_id"]
assert source_use_graph_example["survey_design_binding"]["profile_sha256"] == survey_design_digest
assert source_use_graph_example["source_classification_binding"]["profile_id"] == source_crosswalk["profile_id"]
assert source_use_graph_example["source_classification_binding"]["profile_sha256"] == example_source_digest
source_use_household_ids = [h["household_id"] for h in source_use_graph_example["expected_households"]]
source_use_relation_ids = [r["relation_id"] for r in source_use_graph_example["source_use_relations"]]
source_use_source_ids = [s["source_id"] for s in source_use_graph_example["sources"]]
assert len(source_use_household_ids) == len(set(source_use_household_ids))
assert len(source_use_relation_ids) == len(set(source_use_relation_ids))
assert len(source_use_source_ids) == len(set(source_use_source_ids))
assert all(r["household_id"] in set(source_use_household_ids) for r in source_use_graph_example["source_use_relations"])
assert all(r["source_id"] in set(source_use_source_ids) for r in source_use_graph_example["source_use_relations"])
assert len(source_use_household_ids) == 2 and len(source_use_relation_ids) == 5
w1_relations = [r for r in source_use_graph_example["source_use_relations"] if r["questionnaire_context"]["source_question"] == "W1"]
w2_relations = [r for r in source_use_graph_example["source_use_relations"] if r["questionnaire_context"]["source_question"] == "W2"]
assert any(r["role"] == "MAIN" and "DRINKING" in r["purposes"] for r in w1_relations)
assert all(r["role"] != "MAIN" or "DRINKING" not in r["purposes"] for r in w2_relations)
assert any(r["role"] == "EMERGENCY" for r in source_use_graph_example["source_use_relations"])
assert any(r["role"] == "SEASONAL" for r in source_use_graph_example["source_use_relations"])
print("GLOBAL_MULTI_SOURCE_GRAPH_AND_PROFILE_BINDINGS_PASS", len(source_use_household_ids), len(source_use_relation_ids))




survey_design_digest = sha256_bytes(root / "global/examples/complex_survey_design_profile_example_v0.1.json")
expected_design = {
    "profile_id": survey_design_example["profile_id"],
    "profile_sha256": survey_design_digest,
}
assert w5_example["survey_design_binding"] == expected_design
assert expanded_example["survey_design_binding"] == expected_design
assert w5_example["survey_round_id"] == survey_design_example["survey_round_id"]
assert expanded_example["survey_round_id"] == survey_design_example["survey_round_id"]
print("W5_AND_EXPANDED_EXACT_SURVEY_DESIGN_BINDING_PASS")



sampling_plan_schema = json.loads((root / "global/schemas/drinking_water_sampling_plan_v0.1.schema.json").read_text(encoding="utf-8"))
sampling_plan_example = json.loads((root / "global/examples/drinking_water_sampling_coverage_example_v0.1.json").read_text(encoding="utf-8"))
Draft202012Validator(sampling_plan_schema, format_checker=FormatChecker()).validate(sampling_plan_example)

sampling_plan_profile = json.loads((root / "global/drinking_water_sampling_plan_profile_v0.1.json").read_text(encoding="utf-8"))
sampling_plan_profile_schema = json.loads((root / "global/schemas/drinking_water_sampling_plan_profile_v0.1.schema.json").read_text(encoding="utf-8"))
Draft202012Validator(sampling_plan_profile_schema, format_checker=FormatChecker()).validate(sampling_plan_profile)

sampling_plan_profile_digest = sha256_bytes(root / "global/drinking_water_sampling_plan_profile_v0.1.json")
assert sampling_plan_example["sampling_plan_binding"]["profile_id"] == sampling_plan_profile["profile_id"]
assert sampling_plan_example["sampling_plan_binding"]["profile_sha256"] == sampling_plan_profile_digest
assert sampling_plan_profile["global_numeric_limits_defined"] is False
assert sampling_plan_profile["universal_sampling_frequency_defined"] is False

system_ids = [item["system_id"] for item in sampling_plan_example["water_systems"]]
point_ids = [item["point_id"] for item in sampling_plan_example["sampling_points"]]
slot_ids = [item["slot_id"] for item in sampling_plan_example["expected_sample_slots"]]
sample_ids = [item["sample_id"] for item in sampling_plan_example["samples"]]
assert len(system_ids) == len(set(system_ids))
assert len(point_ids) == len(set(point_ids))
assert len(slot_ids) == len(set(slot_ids))
assert len(sample_ids) == len(set(sample_ids))
system_by_id = {item["system_id"]: item for item in sampling_plan_example["water_systems"]}
point_by_id = {item["point_id"]: item for item in sampling_plan_example["sampling_points"]}
slot_by_id = {item["slot_id"]: item for item in sampling_plan_example["expected_sample_slots"]}
sample_by_id = {item["sample_id"]: item for item in sampling_plan_example["samples"]}
assert all(item["system_id"] in system_by_id for item in sampling_plan_example["sampling_points"])
assert all(item["system_id"] in system_by_id and item["point_id"] in point_by_id for item in sampling_plan_example["expected_sample_slots"])
assert all(point_by_id[item["point_id"]]["system_id"] == item["system_id"] for item in sampling_plan_example["expected_sample_slots"])
assert all(item["slot_id"] in slot_by_id for item in sampling_plan_example["samples"])
for sample in sampling_plan_example["samples"]:
    slot = slot_by_id[sample["slot_id"]]
    assert sample["system_id"] == slot["system_id"]
    assert sample["point_id"] == slot["point_id"]
    assert sample["parameter_id"] == slot["parameter_id"]
    assert sample["unit"] == slot["required_unit"]
    assert sample["analytical_method_id"] == slot["required_method_profile_id"]
assert all(item["associated_sample_id"] in sample_by_id for item in sampling_plan_example["quality_control_records"])
assert sampling_plan_example["claim_ceiling"] == "SAMPLING_PLAN_COVERAGE_AND_EVIDENCE_INTEGRITY_ONLY_NOT_WATER_SAFETY_CERTIFICATION"
print("GLOBAL_DRINKING_WATER_SAMPLING_PLAN_SCHEMA_AND_BINDINGS_PASS", len(slot_ids), len(sample_ids))
