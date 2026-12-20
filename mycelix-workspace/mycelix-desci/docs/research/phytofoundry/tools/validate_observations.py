#!/usr/bin/env python3
"""Validate PhytoFoundry JSONL observations and cross-record invariants."""
from __future__ import annotations
import argparse, json, sys
from collections import Counter, defaultdict
from pathlib import Path
try:
    from jsonschema import Draft202012Validator, FormatChecker
except ImportError:
    Draft202012Validator = FormatChecker = None

def validate_records(schema_path: Path, jsonl_path: Path) -> list[str]:
    if Draft202012Validator is None:
        raise RuntimeError("Install requirements-research.txt (jsonschema required)")
    schema = json.loads(schema_path.read_text(encoding="utf-8"))
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    records, errors = [], []
    for line_no, raw in enumerate(jsonl_path.read_text(encoding="utf-8").splitlines(), start=1):
        if not raw.strip():
            continue
        try:
            record = json.loads(raw)
        except json.JSONDecodeError as exc:
            errors.append(f"line {line_no}: invalid JSON: {exc.msg}")
            continue
        if not isinstance(record, dict):
            errors.append(f"line {line_no}: record must be a JSON object")
            continue
        records.append(record)
        for error in sorted(validator.iter_errors(record), key=lambda e: list(e.absolute_path)):
            location = ".".join(str(part) for part in error.absolute_path) or "$"
            errors.append(f"line {line_no} {location}: {error.message}")

    ids = [r.get("record_id") for r in records if isinstance(r.get("record_id"), str)]
    for record_id, count in Counter(ids).items():
        if count > 1:
            errors.append(f"duplicate record_id: {record_id}")

    entity_signatures, technical_group_parents = {}, defaultdict(set)
    for index, record in enumerate(records, start=1):
        entity = record.get("entity", {})
        replicate = record.get("replicate", {})
        entity_id = entity.get("entity_id")
        if entity_id:
            signature = (str(entity.get("entity_type")), str(entity.get("source_local_id")))
            previous = entity_signatures.get(entity_id)
            if previous is not None and previous != signature:
                errors.append(
                    f"record {record.get('record_id', index)}: entity_id {entity_id!r} "
                    "has conflicting type/source-local identity"
                )
            entity_signatures[entity_id] = signature
        if replicate.get("replicate_class") == "technical":
            parent = replicate.get("biological_parent_entity_id")
            if not parent:
                errors.append(f"record {record.get('record_id', index)}: technical replicate has no biological parent")
            group_id = replicate.get("replicate_group_id")
            if group_id and parent:
                technical_group_parents[group_id].add(parent)
        if record.get("model_readiness") == "eligible_for_reviewed_analysis":
            if entity.get("identity_status") != "verified":
                errors.append(f"record {record.get('record_id', index)}: model-ready record lacks verified entity identity")
            if replicate.get("replicate_class") == "unknown":
                errors.append(f"record {record.get('record_id', index)}: model-ready record has unknown replicate class")
            if record.get("observation", {}).get("result_status") not in {
                "observed", "below_detection_limit", "below_quantification_limit"
            }:
                errors.append(f"record {record.get('record_id', index)}: model-ready record has no analytical result")
    for group_id, parents in technical_group_parents.items():
        if len(parents) > 1:
            errors.append(f"technical replicate group {group_id!r} spans multiple biological parents: {sorted(parents)}")
    return errors

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--schema", required=True, type=Path)
    parser.add_argument("--input", required=True, type=Path, help="JSON Lines file")
    args = parser.parse_args()
    try:
        errors = validate_records(args.schema, args.input)
    except (OSError, json.JSONDecodeError, RuntimeError, ValueError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        return 1
    print(f"PASS: {args.input}")
    print("NOTE: semantic validity is not biological validity or independent replication")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
