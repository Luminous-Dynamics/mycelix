#!/usr/bin/env python3
"""Validate ZA-REGEN-WATER-ENTERPRISE-001 synthetic fixtures.

Uses only the Python standard library. Implements the JSON Schema subset used
by scenario-v0.1.schema.json, then checks cross-field water, finance, evidence,
and claim-ceiling invariants. It is not a complete Draft 2020-12 validator.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

ALLOWED_DISPOSITIONS = {"BLOCKED", "INDETERMINATE", "NOT_ESTIMABLE"}


def _type_ok(value: Any, expected: Any) -> bool:
    types = expected if isinstance(expected, list) else [expected]
    for kind in types:
        if kind == "object" and isinstance(value, dict):
            return True
        if kind == "array" and isinstance(value, list):
            return True
        if kind == "string" and isinstance(value, str):
            return True
        if kind == "boolean" and isinstance(value, bool):
            return True
        if kind == "integer" and isinstance(value, int) and not isinstance(value, bool):
            return True
        if kind == "number" and isinstance(value, (int, float)) and not isinstance(value, bool):
            return True
        if kind == "null" and value is None:
            return True
    return False


def _validate_schema(value: Any, schema: dict[str, Any], path: str = "$") -> list[str]:
    errors: list[str] = []
    if "const" in schema and value != schema["const"]:
        errors.append(f"{path}: expected const {schema['const']!r}")
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{path}: value {value!r} is outside enum")
    if "type" in schema and not _type_ok(value, schema["type"]):
        return errors + [f"{path}: expected type {schema['type']!r}"]

    if isinstance(value, str):
        if len(value) < schema.get("minLength", 0):
            errors.append(f"{path}: shorter than minLength")
        pattern = schema.get("pattern")
        if pattern and re.search(pattern, value) is None:
            errors.append(f"{path}: does not match pattern {pattern!r}")
        if schema.get("format") == "date-time":
            try:
                datetime.fromisoformat(value.replace("Z", "+00:00"))
            except ValueError:
                errors.append(f"{path}: invalid date-time")

    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            errors.append(f"{path}: below minimum")
        if "maximum" in schema and value > schema["maximum"]:
            errors.append(f"{path}: above maximum")

    if isinstance(value, list):
        if len(value) < schema.get("minItems", 0):
            errors.append(f"{path}: fewer than minItems")
        if schema.get("uniqueItems") and len({json.dumps(x, sort_keys=True) for x in value}) != len(value):
            errors.append(f"{path}: items are not unique")
        if "items" in schema:
            for index, item in enumerate(value):
                errors.extend(_validate_schema(item, schema["items"], f"{path}[{index}]"))

    if isinstance(value, dict):
        for key in schema.get("required", []):
            if key not in value:
                errors.append(f"{path}: missing required property {key!r}")
        properties = schema.get("properties", {})
        if schema.get("additionalProperties") is False:
            for key in value:
                if key not in properties:
                    errors.append(f"{path}: unexpected property {key!r}")
        for key, child_schema in properties.items():
            if key in value:
                errors.extend(_validate_schema(value[key], child_schema, f"{path}.{key}"))

        for clause in schema.get("allOf", []):
            if "if" in clause:
                condition_errors = _validate_schema(value, clause["if"], path)
                if not condition_errors and "then" in clause:
                    errors.extend(_validate_schema(value, clause["then"], path))
                elif condition_errors and "else" in clause:
                    errors.extend(_validate_schema(value, clause["else"], path))
            else:
                errors.extend(_validate_schema(value, clause, path))

        if "anyOf" in schema:
            if not any(not _validate_schema(value, option, path) for option in schema["anyOf"]):
                errors.append(f"{path}: did not satisfy anyOf")

    return errors


def validate_documents(
    scenario: dict[str, Any], schema: dict[str, Any], hostile: dict[str, Any]
) -> list[str]:
    errors = _validate_schema(scenario, schema)

    if scenario.get("evidence_scope") != "synthetic_only":
        errors.append("scenario must remain synthetic_only")
    if scenario.get("evaluation", {}).get("claim_disposition") != "NOT_ESTIMABLE":
        errors.append("synthetic scenario must not claim causal additionality")

    water = scenario.get("water", {}).get("physical_balance", {})
    try:
        nrv = water["system_input_volume_m3"] - water["billed_authorized_consumption_m3"]
        classified = (
            water["unbilled_authorized_consumption_m3"]
            + water["apparent_losses_m3"]
            + water["real_losses_m3"]
        )
        gap = nrv - classified
        if nrv != water["derived_non_revenue_water_m3"]:
            errors.append("NRW must equal system input minus billed authorized consumption")
        if classified != water["accounted_nrw_components_m3"]:
            errors.append("classified NRW components do not match their sum")
        if gap != water["unallocated_nrw_component_gap_m3"]:
            errors.append("unallocated NRW component gap is incorrect")
        if water["residual_is_nrw_loss_component"] is not False:
            errors.append("water-balance residual must never be promoted to an NRW loss component")
        residual = abs(water["water_balance_residual_m3"])
        tolerance = water["closure_tolerance_m3"]
        expected_closure = "closed" if residual <= tolerance else "not_closed"
        if water["closure_status"] != expected_closure:
            errors.append(f"closure status should be {expected_closure!r}")
    except (KeyError, TypeError) as exc:
        errors.append(f"water balance missing or malformed: {exc}")

    support = scenario.get("intervention", {}).get("public_support", [])
    for item in support:
        if item.get("kind") == "guarantee":
            if item.get("cash_contribution") is not False or "amount_minor" in item:
                errors.append(f"guarantee {item.get('id')} is misrepresented as cash")
            if "notional_minor" not in item:
                errors.append(f"guarantee {item.get('id')} is missing notional")
        if item.get("kind") == "grant" and "amount_minor" not in item:
            errors.append(f"grant {item.get('id')} is missing cash amount")

    sources = {item.get("id"): item for item in scenario.get("sources", [])}
    compiled = sources.get("SRC-THIRD-PARTY-COMPILATION")
    if compiled and compiled.get("independence_group") == "OPERATOR-01":
        if "not_independent" not in compiled.get("claim_ceiling", ""):
            errors.append("operator-derived compilation must not claim independent corroboration")

    service = scenario.get("water", {}).get("service_observation", {})
    if service.get("household_tap_measurement") not in {"not_available", "measured"}:
        errors.append("unexpected household tap evidence state")
    if service.get("claim_ceiling") == "household_safe_water_verified" and service.get("household_tap_measurement") != "measured":
        errors.append("household service claim exceeds measurement evidence")

    outcomes = scenario.get("enterprise", {}).get("outcomes", {})
    if scenario.get("evaluation", {}).get("identification_status") == "not_identified":
        if outcomes.get("status") == "observed" and scenario.get("evaluation", {}).get("claim_disposition") == "SUPPORTED":
            errors.append("unidentified counterfactual cannot support a causal impact claim")

    cases = hostile.get("cases", [])
    ids = [case.get("id") for case in cases]
    if hostile.get("count") != len(cases):
        errors.append("hostile count field does not match cases length")
    if len(ids) != len(set(ids)):
        errors.append("hostile case IDs are not unique")
    if any(case.get("expected_disposition") not in ALLOWED_DISPOSITIONS for case in cases):
        errors.append("hostile panel contains an unsupported expected disposition")

    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--schema", type=Path, required=True)
    parser.add_argument("--hostile", type=Path, required=True)
    args = parser.parse_args()

    try:
        scenario = json.loads(args.scenario.read_text(encoding="utf-8"))
        schema = json.loads(args.schema.read_text(encoding="utf-8"))
        hostile = json.loads(args.hostile.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"INPUT_ERROR: {exc}", file=sys.stderr)
        return 2

    errors = validate_documents(scenario, schema, hostile)
    if errors:
        print("FAIL")
        for error in errors:
            print(f"- {error}")
        return 1

    water = scenario["water"]["physical_balance"]
    print("PASS_CUSTOM_SCHEMA_SUBSET_AND_DOMAIN_INVARIANTS")
    print(f"hostile_cases={len(hostile['cases'])}")
    print(f"nrw_m3={water['derived_non_revenue_water_m3']}")
    print(f"nrw_percent={100 * water['derived_non_revenue_water_m3'] / water['system_input_volume_m3']:.3f}")
    print(f"classified_nrw_components_m3={water['accounted_nrw_components_m3']}")
    print(f"unallocated_nrw_gap_m3={water['unallocated_nrw_component_gap_m3']}")
    print(f"water_balance_closure={water['closure_status']}")
    print(f"causal_claim={scenario['evaluation']['claim_disposition']}")
    print("LIMITATION=custom schema subset; not full Draft 2020-12 conformance or owner-runtime integration")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
