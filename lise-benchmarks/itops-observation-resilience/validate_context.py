#!/usr/bin/env python3
"""Synthetic operational context-package qualification adapter (not a graph engine)."""
from __future__ import annotations

import json
import pathlib
import sys
from datetime import datetime
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker

ROOT = pathlib.Path(__file__).resolve().parent
CASES = ROOT / "context-cases-v0.1.json"
SCHEMA = ROOT / "context-schema-v0.1.json"
EXPECTED = ROOT / "context-expected-v0.1.json"


class ContextError(ValueError):
    pass


def require(ok: bool, message: str) -> None:
    if not ok:
        raise ContextError(message)


def load(path: pathlib.Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ContextError(f"cannot load {path.name}: {exc}") from exc


def parse_time(value: str) -> datetime:
    return datetime.fromisoformat(value.replace("Z", "+00:00"))


def validate_schema(instance: Any, schema: Any, label: str) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(instance), key=lambda error: list(error.path))
    if errors:
        first = errors[0]
        raise ContextError(f"{label}: schema violation at {list(first.path)}: {first.message}")


def validate_graph(case: dict[str, Any]) -> dict[str, dict[str, Any]]:
    items = case["items"]
    ids = [item["item_id"] for item in items]
    require(len(ids) == len(set(ids)), f"{case['case_id']}: duplicate context item ID")
    indexed = {item["item_id"]: item for item in items}
    edge_ids = [edge["edge_id"] for edge in case["edges"]]
    require(len(edge_ids) == len(set(edge_ids)), f"{case['case_id']}: duplicate context edge ID")

    adjacency: dict[str, list[str]] = {item_id: [] for item_id in ids}
    indegree: dict[str, int] = {item_id: 0 for item_id in ids}
    for edge in case["edges"]:
        source, target = edge["from"], edge["to"]
        require(source in indexed and target in indexed, f"{case['case_id']}: dangling context edge")
        if edge["kind"] in {"DERIVED_FROM", "DEPENDS_ON", "SUPERSEDES"}:
            adjacency[source].append(target)
            indegree[target] += 1

    queue = [item_id for item_id in ids if indegree[item_id] == 0]
    visited = 0
    while queue:
        source = queue.pop()
        visited += 1
        for target in adjacency[source]:
            indegree[target] -= 1
            if indegree[target] == 0:
                queue.append(target)
    require(visited == len(ids), f"{case['case_id']}: dependency/derivation cycle")
    return indexed


def invalidated_items(case: dict[str, Any], indexed: dict[str, dict[str, Any]]) -> set[str]:
    adjacency: dict[str, list[str]] = {item_id: [] for item_id in indexed}
    for edge in case["edges"]:
        if edge["kind"] in {"DERIVED_FROM", "DEPENDS_ON", "SUPERSEDES"}:
            adjacency[edge["from"]].append(edge["to"])

    invalidated = {
        item_id
        for item_id, item in indexed.items()
        if item["correction_status"] in {"SUPERSEDED", "UNDER_REVIEW"}
    }
    stack = list(invalidated)
    while stack:
        source = stack.pop()
        for target in adjacency[source]:
            if target not in invalidated:
                invalidated.add(target)
                stack.append(target)
    return invalidated


def classify(case: dict[str, Any]) -> str:
    indexed = validate_graph(case)
    items = case["items"]
    as_of = parse_time(case["knowledge_as_of"])

    if any(item["rights_status"] != "ALLOWED" for item in items):
        if any(item["rights_status"] == "UNKNOWN" for item in items):
            return "QUARANTINED_RIGHTS_UNKNOWN"
        return "QUARANTINED_RIGHTS_DENIED"

    if any(
        item["subject_digest"] != case["target_subject_digest"]
        or item["scope_digest"] != case["target_scope_digest"]
        for item in items
    ):
        return "BLOCKED_SCOPE"

    # Event/effective time does not make an item known at an earlier frontier.
    if any(parse_time(item["observed_at"]) > as_of for item in items):
        return "NOT_AVAILABLE_AT_FRONTIER"
    if any(parse_time(item["effective_at"]) > as_of for item in items):
        return "NOT_EFFECTIVE_AT_FRONTIER"

    for item in items:
        age_seconds = (as_of - parse_time(item["observed_at"])).total_seconds()
        if age_seconds < 0:
            return "NOT_AVAILABLE_AT_FRONTIER"
        if item["validity"] == "STALE" or age_seconds > case["max_age_seconds"]:
            return "STALE_NOT_CURRENT"
        if item["validity"] == "UNKNOWN":
            return "INDETERMINATE_CURRENTNESS"

    invalidated = invalidated_items(case, indexed)
    if invalidated:
        return "INVALIDATED_REPLAN_REQUIRED"

    conflict = any(edge["kind"] == "CONFLICTS_WITH" for edge in case["edges"])
    by_predicate: dict[str, set[str]] = {}
    for item in items:
        by_predicate.setdefault(item["predicate"], set()).add(item["value"])
    conflict = conflict or any(len(values) > 1 for values in by_predicate.values())
    if conflict:
        if case.get("resolution") != "UNRESOLVED":
            return "INVALID_CONFLICT_RESOLUTION_RECEIPT_MISSING"
        return "CONFLICT_PRESERVED"

    # A provider-originated report can describe the provider's assertion, not an
    # independently observed external effect, regardless of context retrieval mode.
    if (
        case.get("target_claim") == "external.effect"
        and any(item["kind"] == "PROVIDER_REPORT" for item in items)
    ):
        return "CONTEXT_ONLY_NOT_EFFECT_PROOF"

    if case["require_independent"]:
        if any(item["source_relationship"] == "KNOWN_SHARED_DEPENDENCY" for item in items):
            return "DEPENDENT_NOT_INDEPENDENT"
        roots: dict[str, set[str]] = {}
        for item in items:
            for root in item["provenance_roots"]:
                roots.setdefault(root, set()).add(item["source_id"])
        if any(len(sources) > 1 for sources in roots.values()):
            return "DEPENDENT_NOT_INDEPENDENT"
        if any(
            item["source_relationship"] == "UNKNOWN"
            or not item["provenance_roots"]
            or item["owner_qualification"] != "VERIFIED_FOR_DECLARED_CONTEXT"
            for item in items
        ):
            return "INDETERMINATE_LINEAGE"

    if any(item["owner_qualification"] != "VERIFIED_FOR_DECLARED_CONTEXT" for item in items):
        return "INDETERMINATE_SOURCE_QUALIFICATION"

    return "ADMISSIBLE_CONTEXT"


def validate_all() -> list[tuple[str, str]]:
    cases = load(CASES)
    schema = load(SCHEMA)
    expected_doc = load(EXPECTED)
    require(cases["benchmark_id"] == expected_doc["benchmark_id"], "benchmark ID mismatch")
    validate_schema(cases, schema, "context cases")

    expected = {item["case_id"]: item["disposition"] for item in expected_doc["expected"]}
    require(len(expected) == len(expected_doc["expected"]), "duplicate expected case ID")
    actual_ids = {case["case_id"] for case in cases["cases"]}
    require(actual_ids == set(expected), "context case/oracle identity set mismatch")

    reports = []
    for case in cases["cases"]:
        disposition = classify(case)
        wanted = expected[case["case_id"]]
        require(disposition == wanted, f"{case['case_id']}: expected {wanted}, derived {disposition}")
        reports.append((case["case_id"], disposition))
    return reports


def main() -> int:
    try:
        reports = validate_all()
    except (ContextError, KeyError, TypeError, ValueError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    print(f"PASS: {len(reports)} synthetic context-package known answers")
    for case_id, disposition in reports:
        print(f"CASE\t{case_id}\t{disposition}")
    print("PASS: scope, rights, freshness, correction, conflict and evidence claim ceilings remain distinct")
    print("LIMIT: source-owner fields are fixture inputs; this adapter does not authenticate the underlying sources")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
