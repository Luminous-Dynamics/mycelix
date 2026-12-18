#!/usr/bin/env python3
"""Semantic validator for LEX Claim Dependency Certificate v1.

Uses only the Python standard library. JSON Schema validation is a separate
step; this module enforces cross-field temporal and epistemic invariants.
"""
from __future__ import annotations

from datetime import date, datetime
from typing import Any
from urllib.parse import urlparse
import re


_HEX_SHA256 = re.compile(r"^[0-9a-fA-F]{64}$")


def _date(value: Any, field: str, errors: list[str]) -> date | None:
    if not isinstance(value, str):
        errors.append(f"{field}: expected ISO-8601 date string")
        return None
    try:
        return date.fromisoformat(value)
    except ValueError:
        errors.append(f"{field}: invalid ISO-8601 date")
        return None


def _datetime(value: Any, field: str, errors: list[str]) -> datetime | None:
    if not isinstance(value, str):
        errors.append(f"{field}: expected ISO-8601 datetime string")
        return None
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
        if parsed.tzinfo is None:
            errors.append(f"{field}: timezone offset is required")
            return None
        return parsed
    except ValueError:
        errors.append(f"{field}: invalid ISO-8601 datetime")
        return None


def _uri(value: Any, field: str, errors: list[str]) -> None:
    if not isinstance(value, str):
        errors.append(f"{field}: URI must be a string")
        return
    parsed = urlparse(value)
    if parsed.scheme not in {"https", "http"} or not parsed.netloc:
        errors.append(f"{field}: absolute HTTP(S) URI required")


def validate_certificate(cert: dict[str, Any]) -> list[str]:
    """Return semantic violations; an empty list means these checks passed."""
    errors: list[str] = []
    if not isinstance(cert, dict):
        return ["certificate: expected object"]

    legal_as_of = _date(cert.get("legal_as_of"), "legal_as_of", errors)
    known_as_of = _date(cert.get("known_as_of"), "known_as_of", errors)
    if legal_as_of and known_as_of and legal_as_of > known_as_of:
        errors.append("legal_as_of: cannot be later than known_as_of")

    status = cert.get("status")
    if status not in {
        "supported", "refuted", "underdetermined",
        "not_applicable", "superseded", "unreviewed",
    }:
        errors.append("status: unsupported epistemic status")

    claim_id = cert.get("claim_id")
    if not isinstance(claim_id, str) or not claim_id.strip():
        errors.append("claim_id: non-empty identifier required")

    deps = cert.get("dependency_claim_ids", [])
    if isinstance(deps, list) and claim_id in deps:
        errors.append("dependency_claim_ids: claim cannot depend on itself")

    missing = cert.get("missing_prerequisites")
    if not isinstance(missing, list):
        errors.append("missing_prerequisites: array required")
        missing = []

    completeness = cert.get("completeness")
    if not isinstance(completeness, dict):
        errors.append("completeness: object required")
        completeness = {}
    inventory_status = completeness.get("inventory_status")

    review = cert.get("review")
    if not isinstance(review, dict):
        errors.append("review: object required")
        review = {}
    disposition = review.get("disposition")
    reviewed_at = None
    if disposition == "approved":
        reviewed_at = _datetime(review.get("reviewed_at"), "review.reviewed_at", errors)
        if reviewed_at and known_as_of and reviewed_at.date() > known_as_of:
            errors.append("review: approval occurred after known_as_of")

    authorities = cert.get("authority_refs")
    if not isinstance(authorities, list):
        errors.append("authority_refs: array required")
        authorities = []

    for index, authority in enumerate(authorities):
        prefix = f"authority_refs[{index}]"
        if not isinstance(authority, dict):
            errors.append(f"{prefix}: expected object")
            continue
        _uri(authority.get("source_uri"), f"{prefix}.source_uri", errors)
        if not isinstance(authority.get("exact_span"), str) or not authority["exact_span"].strip():
            errors.append(f"{prefix}.exact_span: non-empty source span required")
        if not isinstance(authority.get("content_digest"), str) or not _HEX_SHA256.fullmatch(authority["content_digest"]):
            errors.append(f"{prefix}.content_digest: SHA-256 hex digest required")
        valid_from = _date(authority.get("valid_from"), f"{prefix}.valid_from", errors)
        valid_to_value = authority.get("valid_to")
        valid_to = None
        if valid_to_value is not None:
            valid_to = _date(valid_to_value, f"{prefix}.valid_to", errors)
        if legal_as_of and valid_from and valid_from > legal_as_of:
            errors.append(f"{prefix}: authority not yet valid at legal_as_of")
        if legal_as_of and valid_to and valid_to < legal_as_of:
            errors.append(f"{prefix}: authority expired before legal_as_of")

    evidence = cert.get("evidence_refs")
    if not isinstance(evidence, list):
        errors.append("evidence_refs: array required")
        evidence = []
    for index, item in enumerate(evidence):
        prefix = f"evidence_refs[{index}]"
        if not isinstance(item, dict):
            errors.append(f"{prefix}: expected object")
            continue
        _uri(item.get("source_uri"), f"{prefix}.source_uri", errors)
        if not isinstance(item.get("exact_span"), str) or not item["exact_span"].strip():
            errors.append(f"{prefix}.exact_span: non-empty source span required")
        if not isinstance(item.get("content_digest"), str) or not _HEX_SHA256.fullmatch(item["content_digest"]):
            errors.append(f"{prefix}.content_digest: SHA-256 hex digest required")
        recorded_at = _datetime(item.get("recorded_at"), f"{prefix}.recorded_at", errors)
        if recorded_at and known_as_of and recorded_at.date() > known_as_of:
            errors.append(f"{prefix}: evidence was recorded after known_as_of")

    if status == "supported":
        if not authorities:
            errors.append("supported: at least one authority reference is required")
        if any(a.get("review_status") != "approved" for a in authorities if isinstance(a, dict)):
            errors.append("supported: every cited authority must be approved")
        if missing:
            errors.append("supported: missing_prerequisites must be empty")
        if inventory_status != "complete_within_scope":
            errors.append("supported: source inventory must be complete within declared scope")
        if disposition != "approved":
            errors.append("supported: reviewer disposition must be approved")
        if cert.get("defeaters"):
            errors.append("supported: unresolved defeaters must be empty")

    if status == "underdetermined" and not cert.get("reason_codes") and not missing:
        errors.append("underdetermined: reason_codes or missing_prerequisites required")

    if status == "unreviewed" and disposition not in {"pending", "not_reviewed"}:
        errors.append("unreviewed: review disposition must be pending or not_reviewed")

    kind = cert.get("claim_kind")
    if kind in {"interpretive", "normative"} and status == "supported":
        if review.get("reviewer_role") != "legal_expert":
            errors.append("supported interpretive/normative claim requires legal_expert review")

    return errors


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("certificate", type=Path)
    args = parser.parse_args()
    with args.certificate.open(encoding="utf-8") as stream:
        payload = json.load(stream)
    violations = validate_certificate(payload)
    if violations:
        for violation in violations:
            print(f"FAIL: {violation}")
        raise SystemExit(1)
    print("PASS: semantic certificate checks")
