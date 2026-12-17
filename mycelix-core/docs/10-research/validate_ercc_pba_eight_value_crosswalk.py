from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker

ROOT = Path(__file__).resolve().parent
VALUE_IDS = {
    "autonomy", "dignity", "participation", "equity",
    "transparency", "sustainability", "knowledge", "solidarity",
}
FORBIDDEN_KEYS = {
    "score", "overall_score", "aggregate_score", "composite_score",
    "weight", "vote_weight", "rank", "tier", "human_value_score",
    "overall_status", "overall_rating", "aggregate_status", "aggregate_disposition",
}
ALLOWED_SUBJECTS = {
    "institution", "programme", "policy", "decision", "service", "resource_allocation",
}


def load_json(name: str) -> Any:
    return json.loads((ROOT / name).read_text(encoding="utf-8"))


def _walk_keys(value: Any, path: str = "$") -> list[str]:
    found: list[str] = []
    if isinstance(value, dict):
        for key, child in value.items():
            if key.casefold() in FORBIDDEN_KEYS:
                found.append(f"{path}.{key}")
            found.extend(_walk_keys(child, f"{path}.{key}"))
    elif isinstance(value, list):
        for index, child in enumerate(value):
            found.extend(_walk_keys(child, f"{path}[{index}]"))
    return found


def validate_manifest(manifest: dict[str, Any], schema: dict[str, Any]) -> None:
    Draft202012Validator.check_schema(schema)
    errors = sorted(Draft202012Validator(schema).iter_errors(manifest), key=lambda e: list(e.path))
    if errors:
        raise ValueError("manifest schema errors: " + "; ".join(e.message for e in errors))
    values = manifest["value_lenses"]
    value_ids = [value["value_id"] for value in values]
    if set(value_ids) != VALUE_IDS or len(value_ids) != len(VALUE_IDS):
        raise ValueError("manifest must define each of the eight value lenses exactly once")
    obligation_ids = {
        value["value_id"]: {ob["obligation_id"] for ob in value["obligations"]}
        for value in values
    }
    if sum(len(items) for items in obligation_ids.values()) != len(set().union(*obligation_ids.values())):
        raise ValueError("obligation IDs must be globally unique across value lenses")
    value_by_id = {value["value_id"]: value for value in values}
    for value in values:
        if not value["obligations"]:
            raise ValueError(f"{value['value_id']} has no obligations")
    bindings = manifest["scenario_bindings"]
    ids = [x["scenario_id"] for x in bindings]
    expected = {f"ERCC-PBA-{n:03d}" for n in range(1, 28)}
    if len(ids) != 27 or set(ids) != expected:
        raise ValueError("scenario bindings must cover ERCC-PBA-001 through ERCC-PBA-027 exactly once")
    for binding in bindings:
        if binding["primary_value"] not in VALUE_IDS:
            raise ValueError(f"invalid primary value for {binding['scenario_id']}")
        if binding["primary_value"] in binding["secondary_values"]:
            raise ValueError(f"primary value repeated as secondary for {binding['scenario_id']}")
        if not set(binding["secondary_values"]).issubset(VALUE_IDS):
            raise ValueError(f"invalid secondary value for {binding['scenario_id']}")
        if binding["scenario_id"] not in value_by_id[binding["primary_value"]]["scenario_ids"]:
            raise ValueError(f"primary lens does not list {binding['scenario_id']}")
        for secondary in binding["secondary_values"]:
            if binding["scenario_id"] not in value_by_id[secondary]["scenario_ids"]:
                raise ValueError(f"secondary lens {secondary} does not list {binding['scenario_id']}")
    for value in values:
        declared_ids = set(value["scenario_ids"])
        for scenario_id in declared_ids:
            binding = next(item for item in bindings if item["scenario_id"] == scenario_id)
            if value["value_id"] != binding["primary_value"] and value["value_id"] not in binding["secondary_values"]:
                raise ValueError(f"scenario/value mismatch: {scenario_id} not mapped to {value['value_id']}")
    if _walk_keys(manifest):
        raise ValueError("crosswalk manifest contains prohibited score/rank/weight fields")


def validate_evaluation(record: dict[str, Any], schema: dict[str, Any], manifest: dict[str, Any]) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(record), key=lambda e: list(e.path))
    if errors:
        raise ValueError("evaluation schema errors: " + "; ".join(e.message for e in errors))
    if record["subject"]["kind"] not in ALLOWED_SUBJECTS:
        raise ValueError("evaluation subject must be an institutional/process subject, never a person")
    if _walk_keys(record):
        raise ValueError("evaluation contains prohibited person-score or aggregate-score fields")
    known_obligations = {
        value["value_id"]: {ob["obligation_id"] for ob in value["obligations"]}
        for value in manifest["value_lenses"]
    }
    findings = record["findings"]
    found_values = {finding["value_id"] for finding in findings}
    if found_values != VALUE_IDS:
        raise ValueError("evaluation must include at least one finding for every value lens")
    pairs = [(finding["value_id"], finding["obligation_id"]) for finding in findings]
    if len(pairs) != len(set(pairs)):
        raise ValueError("duplicate finding for the same value/obligation pair")
    for finding in findings:
        value_id = finding["value_id"]
        if finding["obligation_id"] not in known_obligations[value_id]:
            raise ValueError(f"unknown obligation {finding['obligation_id']} for {value_id}")
        disposition = finding["disposition"]
        if disposition in {"SATISFIED", "VIOLATED"} and not finding["evidence_refs"]:
            raise ValueError(f"{disposition} requires evidence references")
        if disposition == "UNKNOWN" and not finding.get("unknown_reason"):
            raise ValueError("UNKNOWN requires an explicit reason")
        if disposition != "UNKNOWN" and finding.get("unknown_reason"):
            raise ValueError("unknown_reason is only valid for UNKNOWN findings")
        if disposition == "CONTESTED" and not finding.get("challenge_ref"):
            raise ValueError("CONTESTED requires a challenge reference")
        if disposition != "CONTESTED" and finding.get("challenge_ref"):
            raise ValueError("challenge_ref is only valid for CONTESTED findings")
        if disposition == "NOT_APPLICABLE":
            na = finding.get("not_applicable")
            if not na or not na.get("rationale") or not na.get("review_ref"):
                raise ValueError("NOT_APPLICABLE requires a rationale and separate review reference")
        elif finding.get("not_applicable"):
            raise ValueError("not_applicable metadata is only valid for NOT_APPLICABLE findings")


def validate_all() -> dict[str, Any]:
    manifest = load_json("ERCC_PBA_EIGHT_VALUE_CROSSWALK_V0_1.json")
    crosswalk_schema = load_json("ERCC_PBA_EIGHT_VALUE_CROSSWALK_V0_1.schema.json")
    evaluation_schema = load_json("ERCC_PBA_EIGHT_VALUE_EVALUATION_V0_1.schema.json")
    example = load_json("ERCC_PBA_EIGHT_VALUE_EVALUATION_V0_1.example.json")
    validate_manifest(manifest, crosswalk_schema)
    validate_evaluation(example, evaluation_schema, manifest)
    return {
        "status": "PASS",
        "value_lenses": len(manifest["value_lenses"]),
        "obligations": sum(len(v["obligations"]) for v in manifest["value_lenses"]),
        "source_scenarios_bound": len(manifest["scenario_bindings"]),
        "evaluation_findings": len(example["findings"]),
        "subject_kind": example["subject"]["kind"],
        "score_fields_present": False,
        "synthetic_only": True,
    }


if __name__ == "__main__":
    print(json.dumps(validate_all(), indent=2))
