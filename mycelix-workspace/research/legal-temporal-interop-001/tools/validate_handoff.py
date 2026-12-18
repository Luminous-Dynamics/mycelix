#!/usr/bin/env python3
"""Fail-closed validator for the synthetic legal temporal handoff profile.

This is not a full JSON Schema implementation or a legal evaluator.
It validates this package's deliberately narrow contract with the Python
standard library and never invokes owner-native obligation evaluators.
"""
from __future__ import annotations

import json
import re
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "fixtures" / "legal-temporal-handoff-v0.1.json"
DIGEST_RE = re.compile(r"^[0-9a-f]{64}$")
EXPECTED_OWNERS = {
    "interpretation": "SYNTHETIC_LEGAL_REVIEWER_FIXTURE",
    "jurisdiction_profile": "#6998",
    "temporal_receipt": "#6069",
    "invalidation_receipt": "#6219",
    "obligation_binding": "#6998",
}


class ContractError(ValueError):
    pass


def parse_time(value: Any, field: str) -> datetime:
    if not isinstance(value, str):
        raise ContractError(f"{field}: expected ISO-8601 string")
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError as exc:
        raise ContractError(f"{field}: invalid ISO-8601 timestamp") from exc
    if parsed.tzinfo is None:
        raise ContractError(f"{field}: timezone offset is required")
    return parsed


def require_object(value: Any, field: str, keys: set[str]) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ContractError(f"{field}: expected object")
    missing = keys - value.keys()
    extra = value.keys() - keys
    if missing:
        raise ContractError(f"{field}: missing keys {sorted(missing)}")
    if extra:
        raise ContractError(f"{field}: unsupported keys {sorted(extra)}")
    return value


def validate_receipt(receipt: Any, expected_owner: str, field: str) -> None:
    r = require_object(receipt, field, {"owner_ref", "artifact_uri", "revision", "sha256"})
    if r["owner_ref"] != expected_owner:
        raise ContractError(f"{field}: owner_ref must be {expected_owner}")
    if not isinstance(r["artifact_uri"], str) or not r["artifact_uri"].startswith("https://example.invalid/"):
        raise ContractError(f"{field}: fixture URI must use reserved example.invalid host")
    if not isinstance(r["revision"], str) or not r["revision"]:
        raise ContractError(f"{field}: revision is required")
    digest = r["sha256"]
    if not isinstance(digest, str) or not DIGEST_RE.fullmatch(digest) or digest == "0" * 64:
        raise ContractError(f"{field}: non-placeholder lowercase SHA-256 is required")


def classify_case(case: dict[str, Any]) -> str:
    """Return only a routing disposition; never a legal applicability result."""
    query = case["query"]
    known_at = parse_time(query["known_at"], "query.known_at")
    parse_time(query["valid_at"], "query.valid_at")

    source = case["source"]
    profile = case["jurisdiction_profile"]
    temporal = case["temporal_receipt"]
    invalidation = case["invalidation_receipt"]
    obligation = case["obligation_binding"]
    interpretation = case["interpretation"]

    # Bind every owner receipt to the exact source/provision/jurisdiction and query.
    if (
        interpretation["source_sha256"] != source["source_sha256"]
        or interpretation["provision_ref"] != source["provision_ref"]
        or interpretation["jurisdiction"] != source["jurisdiction"]
    ):
        return "REJECTED"
    if (
        parse_time(temporal["valid_at"], "temporal_receipt.valid_at")
        != parse_time(query["valid_at"], "query.valid_at")
        or parse_time(temporal["known_at"], "temporal_receipt.known_at")
        != known_at
    ):
        return "REJECTED"
    if invalidation["source_sha256"] != source["source_sha256"]:
        return "REJECTED"
    if (
        obligation["source_sha256"] != source["source_sha256"]
        or obligation["provision_ref"] != source["provision_ref"]
    ):
        return "REJECTED"

    late_value = temporal["late_event_recorded_at"]
    if late_value is not None:
        late_recorded_at = parse_time(late_value, "temporal_receipt.late_event_recorded_at")
        # A late-recorded event cannot enter an earlier as-known-at projection.
        if late_recorded_at > known_at and temporal["late_event_excluded"] is not True:
            return "REJECTED"
        if late_recorded_at <= known_at and temporal["late_event_excluded"] is True:
            return "REJECTED"

    if temporal["status"] == "INVALID_TRACE":
        return "REJECTED"
    if obligation["evaluator_invoked"] is not False:
        return "REJECTED"
    if obligation["binding_status"] in {"STALE", "MISMATCHED", "MISSING"}:
        return "REJECTED"
    if profile["status"] in {"STALE", "MISSING"}:
        return "REJECTED"
    if not (
        source["jurisdiction"] == profile["jurisdiction"] == obligation["jurisdiction"]
    ):
        return "REJECTED"
    if (
        profile["version"] != obligation["profile_version"]
        or profile["sha256"] != obligation["profile_sha256"]
    ):
        return "REJECTED"

    if temporal["status"] in {"INDETERMINATE", "NOT_RUN"}:
        return "INDETERMINATE"
    if temporal["coverage"] != "COMPLETE":
        return "INDETERMINATE"
    if invalidation["status"] in {"INDETERMINATE", "NOT_RUN"}:
        return "INDETERMINATE"
    if invalidation["coverage"] != "COMPLETE":
        return "INDETERMINATE"
    if obligation["binding_status"] == "NOT_RUN":
        return "INDETERMINATE"

    if source["publication_state"] != "OFFICIAL":
        return "REVIEW_REQUIRED"
    if source["commencement_state"] != "COMMENCED":
        return "REVIEW_REQUIRED"
    if case["interpretation"]["status"] not in {"HUMAN_REVIEWED", "AUTHORITY_CONFIRMED"}:
        return "REVIEW_REQUIRED"
    if invalidation["status"] == "REVIEW_REQUIRED":
        return "REVIEW_REQUIRED"
    if case["foreign_evidence_status"] == "AUTHENTICATED_UNRECOGNIZED":
        return "REVIEW_REQUIRED"

    return "HANDOFF_READY"


def validate_case(case: Any, seen_ids: set[str]) -> str:
    if not isinstance(case, dict):
        raise ContractError("case: expected object")
    case_id = case.get("case_id")
    if not isinstance(case_id, str) or not re.fullmatch(r"LEX-TEMP-[0-9]{3}", case_id):
        raise ContractError("case_id: invalid identifier")
    if case_id in seen_ids:
        raise ContractError(f"{case_id}: duplicate case ID")
    seen_ids.add(case_id)

    required = {
        "case_id", "family", "description", "query", "source", "interpretation",
        "jurisdiction_profile", "temporal_receipt", "invalidation_receipt",
        "obligation_binding", "foreign_evidence_status", "expected_disposition",
        "claim_ceiling",
    }
    if set(case) != required:
        raise ContractError(f"{case_id}: required/unsupported top-level case fields differ")
    if case["claim_ceiling"] != "HANDOFF_ONLY":
        raise ContractError(f"{case_id}: claim ceiling promotion is forbidden")

    require_object(case["query"], "query", {"valid_at", "known_at"})
    require_object(
        case["source"], "source",
        {"instrument_ref", "provision_ref", "jurisdiction", "publication_state",
         "commencement_state", "source_sha256"},
    )
    require_object(case["interpretation"], "interpretation", {"receipt", "status", "source_sha256", "provision_ref", "jurisdiction"})
    require_object(
        case["jurisdiction_profile"], "jurisdiction_profile",
        {"receipt", "jurisdiction", "version", "sha256", "status"},
    )
    require_object(
        case["temporal_receipt"], "temporal_receipt",
        {"receipt", "status", "coverage", "late_event_recorded_at", "late_event_excluded", "valid_at", "known_at"},
    )
    require_object(
        case["invalidation_receipt"], "invalidation_receipt",
        {"receipt", "status", "coverage", "source_sha256"},
    )
    require_object(
        case["obligation_binding"], "obligation_binding",
        {"receipt", "obligation_id", "jurisdiction", "profile_version",
         "profile_sha256", "binding_status", "evaluator_invoked", "source_sha256", "provision_ref"},
    )

    for field, expected_owner in EXPECTED_OWNERS.items():
        value = case[field]
        receipt = value["receipt"] if field in {"interpretation", "jurisdiction_profile", "obligation_binding"} else value["receipt"]
        validate_receipt(receipt, expected_owner, f"{case_id}.{field}.receipt")

    if not DIGEST_RE.fullmatch(case["source"]["source_sha256"]):
        raise ContractError(f"{case_id}: source digest malformed")
    if case["jurisdiction_profile"]["sha256"] == "0" * 64:
        raise ContractError(f"{case_id}: placeholder profile digest")
    if case["obligation_binding"]["profile_sha256"] == "0" * 64:
        raise ContractError(f"{case_id}: placeholder obligation digest")

    disposition = classify_case(case)
    if case["expected_disposition"] != disposition:
        raise ContractError(
            f"{case_id}: expected {case['expected_disposition']}, computed {disposition}"
        )
    return disposition


def validate_manifest(manifest: Any) -> dict[str, int]:
    if not isinstance(manifest, dict) or set(manifest) != {"profile", "fixture_notice", "cases"}:
        raise ContractError("manifest must contain only profile, fixture_notice and cases")
    profile = require_object(manifest["profile"], "profile", {"id", "version", "claim_ceiling"})
    if profile != {
        "id": "LEGAL-TEMPORAL-INTEROP-001",
        "version": "0.1",
        "claim_ceiling": "HANDOFF_ONLY",
    }:
        raise ContractError("unsupported profile or claim ceiling")
    if manifest["fixture_notice"] != "SYNTHETIC_NOT_REAL_OWNER_RECEIPTS":
        raise ContractError("fixture notice must make synthetic status explicit")
    cases = manifest["cases"]
    if not isinstance(cases, list) or not cases:
        raise ContractError("cases must be a non-empty array")

    counts = {"HANDOFF_READY": 0, "REVIEW_REQUIRED": 0, "INDETERMINATE": 0, "REJECTED": 0}
    seen: set[str] = set()
    for case in cases:
        counts[validate_case(case, seen)] += 1
    return counts


def main() -> int:
    try:
        manifest = json.loads(FIXTURE.read_text(encoding="utf-8"))
        counts = validate_manifest(manifest)
    except (OSError, json.JSONDecodeError, ContractError) as exc:
        print(f"LEGAL_TEMPORAL_INTEROP_FAIL: {exc}", file=sys.stderr)
        return 1
    total = sum(counts.values())
    print(
        "LEGAL_TEMPORAL_INTEROP_PASS "
        f"cases={total} ready={counts['HANDOFF_READY']} "
        f"review={counts['REVIEW_REQUIRED']} "
        f"indeterminate={counts['INDETERMINATE']} rejected={counts['REJECTED']}"
    )
    print("NONCLAIMS: legal applicability, compliance, authority, truth and enforcement")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
