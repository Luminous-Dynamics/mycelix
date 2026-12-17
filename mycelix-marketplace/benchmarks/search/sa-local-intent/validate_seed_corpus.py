#!/usr/bin/env python3
"""Structural-only validator for synthetic unjudged Mycelix SA intent seeds."""
from __future__ import annotations
import json
import sys
from pathlib import Path

ALLOWED_INTENTS = {
    "product_discovery", "repair", "rental", "capability", "exact_product",
    "group_purchase", "service", "comparison", "substitute_search",
    "need_resolution", "shared_access",
}
ALLOWED_RELATIONS = {
    "exact", "substitute", "complement", "repair_path", "rental_path",
    "service_path", "capability_path",
}


def validate(path: Path) -> list[str]:
    errors: list[str] = []
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    ids: set[str] = set()
    for index, row in enumerate(rows, 1):
        prefix = f"line {index}"
        required = {
            "query_id", "locale", "query", "primary_intent", "expected_relation_types",
            "hard_constraints", "notes", "provenance", "human_judgment_status",
        }
        missing = required - row.keys()
        if missing:
            errors.append(f"{prefix}: missing fields {sorted(missing)}")
            continue
        if row["query_id"] in ids:
            errors.append(f"{prefix}: duplicate query_id {row['query_id']}")
        ids.add(row["query_id"])
        if row["locale"] != "en-ZA":
            errors.append(f"{prefix}: expected locale en-ZA")
        if row["primary_intent"] not in ALLOWED_INTENTS:
            errors.append(f"{prefix}: invalid primary_intent {row['primary_intent']}")
        if not row["expected_relation_types"] or not set(row["expected_relation_types"]) <= ALLOWED_RELATIONS:
            errors.append(f"{prefix}: invalid relation labels")
        if not row["query"].strip() or not isinstance(row["hard_constraints"], list):
            errors.append(f"{prefix}: empty query or malformed constraints")
        if row["provenance"] != "synthetic_seed_unjudged" or row["human_judgment_status"] != "not_annotated":
            errors.append(f"{prefix}: seed must remain explicitly unjudged")
    if len(rows) != 48:
        errors.append(f"expected 48 seeds, found {len(rows)}")
    if len(ids) != len(rows):
        errors.append("query identifiers are not unique")
    return errors


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("queries-en-ZA-v0.1.jsonl")
    errors = validate(path)
    if errors:
        print("\n".join(errors))
        return 1
    print({"status": "PASS", "synthetic_unjudged_seeds": 48, "locale": "en-ZA"})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
