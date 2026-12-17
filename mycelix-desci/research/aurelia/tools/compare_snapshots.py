#!/usr/bin/env python3
"""Deterministic, scope-aware comparison of trial-record snapshots.

Research reference implementation only. It does not fetch records, infer intent,
classify misconduct, establish clinical materiality, or replace expert review.
"""
# SPDX-License-Identifier: AGPL-3.0-or-later
from __future__ import annotations

import argparse
import json
import re
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SCHEMA_VERSION = "aurelia.snapshot.v1"
ALLOWED_AVAILABILITY = {"actual", "estimated", "unknown"}
ALLOWED_HASH_STATES = {"computed", "not_archived", "not_applicable"}
ALLOWED_ASSERTION_STATES = {"observed", "not_reported", "not_obtained", "withheld", "not_applicable"}
ALLOWED_ROLES = {"registered", "planned", "observed", "reported", "unknown"}


class InputError(ValueError):
    """Invalid or internally inconsistent input record."""


def parse_time(value: str) -> datetime:
    if not isinstance(value, str) or not value.strip():
        raise InputError("timestamp must be a non-empty ISO-8601 string")
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError as exc:
        raise InputError(f"invalid ISO-8601 timestamp: {value}") from exc
    if parsed.tzinfo is None:
        raise InputError(f"timestamp must include timezone: {value}")
    return parsed.astimezone(timezone.utc)


def canonical(value: Any) -> str:
    import json
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def validate_snapshot(snapshot: dict[str, Any]) -> None:
    required = (
        "schema_version", "trial_id", "snapshot_id", "provider", "version_id",
        "publicly_available_at", "availability_time_type", "retrieved_at",
        "source_locator", "source_hash_status", "assertions",
    )
    missing = [key for key in required if key not in snapshot]
    if missing:
        raise InputError(f"snapshot missing required fields: {', '.join(missing)}")
    if snapshot["schema_version"] != SCHEMA_VERSION:
        raise InputError(f"unsupported schema_version: {snapshot['schema_version']}")
    if not all(isinstance(snapshot[k], str) and snapshot[k].strip() for k in
               ("trial_id", "snapshot_id", "provider", "version_id", "source_locator")):
        raise InputError("trial_id, snapshot_id, provider, version_id and source_locator must be non-empty strings")
    if snapshot["availability_time_type"] not in ALLOWED_AVAILABILITY:
        raise InputError("availability_time_type must be actual, estimated or unknown")
    if snapshot["availability_time_type"] == "actual":
        parse_time(snapshot["publicly_available_at"])
    elif snapshot["publicly_available_at"] not in (None, "") and not isinstance(snapshot["publicly_available_at"], str):
        raise InputError("publicly_available_at must be a string or null")
    parse_time(snapshot["retrieved_at"])

    hash_state = snapshot["source_hash_status"]
    if hash_state not in ALLOWED_HASH_STATES:
        raise InputError("invalid source_hash_status")
    digest = snapshot.get("source_content_sha256")
    archived = snapshot.get("original_bytes_archived", False)
    if hash_state == "computed":
        if archived is not True or not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
            raise InputError("computed source hash requires archived original bytes and a lowercase SHA-256 digest")
    elif digest not in (None, ""):
        raise InputError("source_content_sha256 must be absent unless status is computed")

    assertions = snapshot["assertions"]
    if not isinstance(assertions, list):
        raise InputError("assertions must be a list")
    keys = []
    for row in assertions:
        if not isinstance(row, dict):
            raise InputError("each assertion must be an object")
        for key in ("assertion_id", "logical_key", "domain", "role", "value_type", "state", "scope", "value"):
            if key not in row:
                raise InputError(f"assertion missing required field: {key}")
        if not all(isinstance(row[k], str) and row[k].strip() for k in
                   ("assertion_id", "logical_key", "domain", "role", "value_type", "state")):
            raise InputError("assertion identifiers, domain, role, value_type and state must be non-empty strings")
        if row["role"] not in ALLOWED_ROLES:
            raise InputError(f"invalid assertion role: {row['role']}")
        if row["state"] not in ALLOWED_ASSERTION_STATES:
            raise InputError(f"invalid assertion state: {row['state']}")
        if not isinstance(row["scope"], dict):
            raise InputError("assertion scope must be an object")
        keys.append(row["logical_key"])
    if len(keys) != len(set(keys)):
        raise InputError("logical_key must be unique within a snapshot")


def cutoff_status(snapshot: dict[str, Any], as_of: datetime) -> str:
    if snapshot["availability_time_type"] != "actual" or not snapshot.get("publicly_available_at"):
        return "INDETERMINATE_AVAILABILITY_TIME"
    available = parse_time(snapshot["publicly_available_at"])
    return "AVAILABLE_AT_CUTOFF" if available <= as_of else "POST_CUTOFF"


def compare_assertion(logical_key: str, before: dict[str, Any] | None,
                      after: dict[str, Any] | None) -> dict[str, Any]:
    row: dict[str, Any] = {"logical_key": logical_key, "before": before, "after": after}
    if before is None:
        row.update(status="PRESENT_IN_NEW_ONLY", interpretation=(
            "No matching assertion was supplied in the earlier snapshot. This does not prove the item was newly added; it may have been omitted or represented differently."
        ))
        return row
    if after is None:
        row.update(status="PRESENT_IN_OLD_ONLY", interpretation=(
            "No matching assertion was supplied in the later snapshot. This does not prove deletion or non-collection."
        ))
        return row
    if before["state"] != "observed" or after["state"] != "observed":
        row.update(status="NOT_ASSESSABLE", interpretation=(
            "At least one source does not provide an observed value. Missing, withheld and not-reported states are not treated as zero or as evidence of no change."
        ))
        return row
    if canonical(before["scope"]) != canonical(after["scope"]):
        row.update(status="NOT_COMPARABLE_SCOPE_DIFFERENCE", interpretation=(
            "Population, analysis set, endpoint, timepoint or other declared scope differs. No direct value comparison is permitted."
        ))
        return row
    if before["role"] != after["role"]:
        status = "PLANNED_VS_OBSERVED_REQUIRES_REVIEW" if {before["role"], after["role"]} == {"planned", "observed"} else "ROLE_CHANGED_REQUIRES_REVIEW"
        row.update(status=status, interpretation=(
            "The assertion's semantic role changed. Retain both values and require human review; do not treat this as an ordinary same-role discrepancy."
        ))
        return row
    if before["value_type"] != after["value_type"]:
        row.update(status="VALUE_TYPE_CHANGED_REQUIRES_REVIEW", interpretation=(
            "The declared value type changed. Human review is required before comparing values."
        ))
        return row
    if canonical(before["value"]) == canonical(after["value"]):
        row.update(status="MATCH", interpretation="Values match exactly under the declared scope, role and value type.")
        return row
    row.update(status="VALUE_CHANGED_REQUIRES_REVIEW", interpretation=(
        "Values differ under the same declared scope, role and value type. This is a candidate change, not a finding of materiality, intent or misconduct."
    ))
    return row


def reconcile(before: dict[str, Any], after: dict[str, Any], as_of_text: str) -> dict[str, Any]:
    validate_snapshot(before)
    validate_snapshot(after)
    if before["trial_id"] != after["trial_id"]:
        raise InputError("trial_id mismatch: snapshots cannot be reconciled")
    if before["availability_time_type"] == "actual" and after["availability_time_type"] == "actual":
        if parse_time(after["publicly_available_at"]) < parse_time(before["publicly_available_at"]):
            raise InputError("snapshot order is not chronological by public availability time")
    if before["snapshot_id"] == after["snapshot_id"]:
        raise InputError("snapshot_id values must differ")
    if before["version_id"] == after["version_id"] and before["provider"] == after["provider"]:
        raise InputError("provider/version_id pair must differ between snapshots")
    as_of = parse_time(as_of_text)
    before_cutoff = cutoff_status(before, as_of)
    after_cutoff = cutoff_status(after, as_of)
    snapshot_status = {before["snapshot_id"]: before_cutoff, after["snapshot_id"]: after_cutoff}
    if before_cutoff == "POST_CUTOFF" or after_cutoff == "POST_CUTOFF":
        status = "NOT_QUALIFIED_TEMPORAL_LEAKAGE"
        reason = "At least one snapshot was not publicly available by the declared as-of time."
    elif before_cutoff != "AVAILABLE_AT_CUTOFF" or after_cutoff != "AVAILABLE_AT_CUTOFF":
        status = "NOT_QUALIFIED_INDETERMINATE_AVAILABILITY"
        reason = "At least one snapshot has an estimated or unknown public-availability time; point-in-time comparison abstains."
    else:
        status = "QUALIFIED_FOR_AS_OF_COMPARISON"
        reason = None
    if reason:
        return {"schema_version": "aurelia.reconciliation.v1", "trial_id": before["trial_id"],
                "as_of": as_of.isoformat(), "status": status, "snapshot_status": snapshot_status,
                "comparisons": [], "limitations": [reason], "scientific_materiality": "NOT_ASSESSED",
                "intent_or_misconduct": "NOT_ASSESSED"}

    left = {row["logical_key"]: row for row in before["assertions"]}
    right = {row["logical_key"]: row for row in after["assertions"]}
    comparisons = [compare_assertion(key, left.get(key), right.get(key))
                   for key in sorted(set(left) | set(right))]
    counts: dict[str, int] = {}
    for row in comparisons:
        counts[row["status"]] = counts.get(row["status"], 0) + 1
    return {
        "schema_version": "aurelia.reconciliation.v1", "trial_id": before["trial_id"],
        "as_of": as_of.isoformat(), "status": status, "snapshot_status": snapshot_status,
        "sources": [{k: snap.get(k) for k in ("snapshot_id", "provider", "version_id",
                    "publicly_available_at", "availability_time_type", "retrieved_at",
                    "source_locator", "source_hash_status", "source_content_sha256")}
                    for snap in (before, after)],
        "comparisons": comparisons,
        "summary": {"comparison_count": len(comparisons), "status_counts": counts,
                    "human_review_required": any("REQUIRES_REVIEW" in r["status"] or r["status"].startswith("PRESENT_IN") for r in comparisons)},
        "scientific_materiality": "NOT_ASSESSED", "intent_or_misconduct": "NOT_ASSESSED",
        "limitations": [
            "Deterministic structural comparison only; no inference of intent, misconduct, materiality or causality.",
            "Scope equality is exact and conservative; scope mismatch causes abstention.",
            "Absence from a supplied record does not prove deletion, zero, non-collection or non-reporting.",
            "Hash metadata is checked for consistency, but this comparator does not independently re-read archived source bytes.",
            "Semantic interpretation and adjudication require trained human reviewers."
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    parser.add_argument("--as-of", required=True, help="ISO-8601 time with timezone")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    try:
        before = json.loads(args.before.read_text(encoding="utf-8"))
        after = json.loads(args.after.read_text(encoding="utf-8"))
        result = reconcile(before, after, args.as_of)
    except (OSError, json.JSONDecodeError, InputError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    rendered = json.dumps(result, indent=2, ensure_ascii=False) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    else:
        print(rendered, end="")
    print(f"{result['status']} — {result.get('summary', {}).get('comparison_count', 0)} comparisons; materiality not assessed", file=sys.stderr)
    return 0 if result["status"] == "QUALIFIED_FOR_AS_OF_COMPARISON" else 3


if __name__ == "__main__":
    raise SystemExit(main())
