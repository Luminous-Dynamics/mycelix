#!/usr/bin/env python3
"""Development-time CCA v0.2 schema and semantic conformance checker.

Requires Python 3.10+ and jsonschema>=4.23,<5.
This is a fixture validator, not a production service or regulatory evaluator.
"""
from __future__ import annotations

import copy
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

try:
    from jsonschema import Draft202012Validator, FormatChecker
except ImportError:
    print("Missing optional development dependency: python -m pip install 'jsonschema>=4.23,<5'", file=sys.stderr)
    raise SystemExit(2)

ROOT = Path(__file__).resolve().parents[1]
SCHEMAS = ROOT / "schemas"
FIXTURES = ROOT / "fixtures"


def load_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def parse_time(value: str) -> datetime:
    return datetime.fromisoformat(value.replace("Z", "+00:00"))


def schema_errors(document: Any, schema: dict[str, Any]) -> list[str]:
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(document), key=lambda err: (list(map(str, err.absolute_path)), err.message))
    return [f"schema:{'.'.join(map(str, err.absolute_path))}: {err.message}" for err in errors]


def semantic_errors(capability: dict[str, Any], evidence_records: list[dict[str, Any]]) -> list[str]:
    errors: list[str] = []
    by_id: dict[str, dict[str, Any]] = {}
    for item in evidence_records:
        evidence_id = item["evidence_id"]
        if evidence_id in by_id:
            errors.append(f"semantic:duplicate-evidence-id:{evidence_id}")
        by_id[evidence_id] = item

    refs = capability.get("evidence_refs", [])
    seen_refs: set[str] = set()
    for ref in refs:
        evidence_id = ref["evidence_id"]
        if evidence_id in seen_refs:
            errors.append(f"semantic:duplicate-evidence-reference:{evidence_id}")
        seen_refs.add(evidence_id)
        if evidence_id not in by_id:
            errors.append(f"semantic:dangling-evidence-reference:{evidence_id}")

    temporal = capability.get("temporal", {})
    valid_from = temporal.get("valid_from")
    valid_until = temporal.get("valid_until")
    if valid_from and valid_until and parse_time(valid_until) <= parse_time(valid_from):
        errors.append("semantic:inverted-validity-window")

    # Index only references that resolve. Evidence kind and state remain separate facts.
    resolved = {
        item["evidence_id"]: by_id[item["evidence_id"]]
        for item in refs
        if item["evidence_id"] in by_id
    }

    status = capability.get("status", {})
    operating_state = status.get("operating_state")
    if operating_state in {"available", "degraded"}:
        admissible = any(
            ref["purpose"] == "supports_operating_state"
            and resolved.get(ref["evidence_id"], {}).get("evidence_state")
                in {"source_owner_declared", "method_reviewed", "independently_reproduced"}
            and resolved.get(ref["evidence_id"], {}).get("evidence_kind")
                not in {"simulation_output", "engineering_model", "synthetic_fixture"}
            and resolved.get(ref["evidence_id"], {}).get("result", {}).get("result_state")
                in {"numeric", "categorical", "document"}
            for ref in refs
        )
        if not admissible:
            errors.append("semantic:operating-state-without-admissible-observation")

    if status.get("qualification_state") == "operationally_qualified":
        qualified = any(
            ref["purpose"] == "qualifies_operational_capability"
            and resolved.get(ref["evidence_id"], {}).get("evidence_state") == "independently_reproduced"
            and resolved.get(ref["evidence_id"], {}).get("evidence_kind")
                in {"direct_observation", "instrument_measurement", "laboratory_result", "independent_inspection"}
            for ref in refs
        )
        if not qualified:
            errors.append("semantic:operational-qualification-without-independent-reproduction")

    seen_dependencies: set[tuple[str, str]] = set()
    for index, dependency in enumerate(capability.get("dependencies", [])):
        key = (dependency["relation"], dependency["target_ref"])
        if key in seen_dependencies:
            errors.append(f"semantic:duplicate-dependency:{index}")
        seen_dependencies.add(key)

        dep_evidence_ids = dependency.get("evidence_refs", [])
        for evidence_id in dep_evidence_ids:
            if evidence_id not in by_id:
                errors.append(f"semantic:dependency-evidence-reference-unresolved:{index}:{evidence_id}")

        if dependency.get("epistemic_state") == "directly_observed":
            observed = any(
                evidence_id in by_id
                and by_id[evidence_id].get("evidence_state") in {"method_reviewed", "independently_reproduced"}
                and by_id[evidence_id].get("evidence_kind")
                    in {"direct_observation", "instrument_measurement", "laboratory_result", "independent_inspection"}
                for evidence_id in dep_evidence_ids
            )
            if not observed:
                errors.append(f"semantic:observed-dependency-without-qualified-evidence:{index}")

        dep_from = dependency.get("valid_from")
        dep_until = dependency.get("valid_until")
        if dep_from and dep_until and parse_time(dep_until) <= parse_time(dep_from):
            errors.append(f"semantic:dependency-inverted-validity-window:{index}")

    if capability.get("claim_ceiling") == "schema_example_only":
        if capability.get("data_classification") != "synthetic":
            errors.append("semantic:schema-example-must-be-synthetic")
        if status.get("operating_state") != "unknown":
            errors.append("semantic:schema-example-cannot-assert-operating-state")

    return errors


def set_path(document: dict[str, Any], path: str, value: Any) -> None:
    parts = path.split(".")
    current: Any = document
    for part in parts[:-1]:
        current = current[int(part)] if isinstance(current, list) else current[part]
    final = parts[-1]
    if isinstance(current, list):
        current[int(final)] = value
    else:
        current[final] = value


def main() -> int:
    capability_schema = load_json(SCHEMAS / "capability-record-v0.2.0.schema.json")
    evidence_schema = load_json(SCHEMAS / "evidence-record-v0.2.0.schema.json")
    capability = load_json(FIXTURES / "water-treatment-capability.synthetic.json")
    evidence = load_json(FIXTURES / "water-treatment-evidence.synthetic.json")
    controls = load_json(FIXTURES / "negative-controls-v0.2.json")

    Draft202012Validator.check_schema(capability_schema)
    Draft202012Validator.check_schema(evidence_schema)

    failures: list[str] = []
    cap_schema = schema_errors(capability, capability_schema)
    ev_schema = schema_errors(evidence, evidence_schema)
    sem = semantic_errors(capability, [evidence])
    if cap_schema or ev_schema or sem:
        failures.extend(cap_schema + [f"evidence:{e}" for e in ev_schema] + sem)
    else:
        print("PASS: base capability fixture, evidence fixture and cross-record semantics")

    rejected = 0
    for control in controls["controls"]:
        mutated = copy.deepcopy(capability)
        set_path(mutated, control["path"], control["value"])
        if "secondary_mutation" in control:
            set_path(mutated, control["secondary_mutation"]["path"], control["secondary_mutation"]["value"])
        candidate_errors = (
            schema_errors(mutated, capability_schema)
            + semantic_errors(mutated, [evidence])
        )
        if control["must_reject"] and candidate_errors:
            rejected += 1
            print(f"PASS: negative control {control['control_id']} rejected")
        else:
            failures.append(
                f"negative-control:{control['control_id']}: expected rejection, got {candidate_errors}"
            )

    print(f"Result: {rejected}/{len(controls['controls'])} negative controls rejected.")
    if failures:
        for failure in failures:
            print(f"FAIL: {failure}", file=sys.stderr)
        return 1
    print("All local CCA v0.2 contract checks passed. This validates only the supplied synthetic fixtures.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
