#!/usr/bin/env python3
"""Fail-closed synthetic legal interoperability TCK; no network or legal evaluator."""
from __future__ import annotations

import json
import re
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "fixtures" / "legal-interop-tck-v0.1.json"
DIGEST = re.compile(r"^[0-9a-f]{64}$")

class ContractError(ValueError):
    pass

def obj(value: Any, keys: set[str], name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ContractError(f"{name}: object required")
    missing, extra = keys - value.keys(), value.keys() - keys
    if missing or extra:
        raise ContractError(f"{name}: missing={sorted(missing)} extra={sorted(extra)}")
    return value

def timestamp(value: Any, name: str) -> datetime:
    if not isinstance(value, str):
        raise ContractError(f"{name}: timestamp string required")
    try:
        out = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError as exc:
        raise ContractError(f"{name}: invalid timestamp") from exc
    if out.tzinfo is None:
        raise ContractError(f"{name}: timezone required")
    return out

def digest(value: Any, name: str) -> None:
    if not isinstance(value, str) or not DIGEST.fullmatch(value) or value == "0" * 64:
        raise ContractError(f"{name}: non-placeholder SHA-256 required")

def permission_result(p: dict[str, Any], as_of: datetime) -> str:
    if p["decision"] == "DENIED":
        return "DENIED"
    if p["decision"] == "UNKNOWN":
        return "INDETERMINATE"
    g = p["grant"]
    if not p["terms_current"]:
        return "REVIEW_REQUIRED"
    if (
        p["source_id"] != g["source_id"]
        or p["content_version"] != g["content_version"]
        or p["terms_version"] != g["terms_version"]
        or p["terms_sha256"] != g["terms_sha256"]
        or p["content_sha256"] != g["content_sha256"]
    ):
        return "REJECTED"
    if (
        p["operation"] not in g["permitted_operations"]
        or p["purpose"] not in g["permitted_purposes"]
        or p["deployment_class"] not in g["permitted_deployment_classes"]
        or p["territory"] not in g["permitted_territories"]
    ):
        return "REJECTED"
    start, end = timestamp(g["valid_from"], "permission.valid_from"), timestamp(g["valid_until"], "permission.valid_until")
    if start > end or not (start <= as_of <= end):
        return "REJECTED"
    return "PERMITTED_FOR_DECLARED_OPERATION"

def translation_result(t: dict[str, Any]) -> str:
    if not t["mapping_implemented"]:
        return "UNSUPPORTED"
    if t["asserted_legal_equivalence"] or t["asserted_authority_equivalence"]:
        return "REJECTED"
    if any(t[k] for k in (
        "unknown_collapsed", "qualifier_dropped", "reservation_dropped",
        "timezone_dropped", "namespace_dropped", "invented_mapping"
    )):
        return "REJECTED"

    buckets = [
        t["preserved_fields"], t["normalized_fields"], t["narrowed_fields"],
        t["widened_fields"], t["unmapped_fields"], t["dropped_fields"]
    ]
    flattened = [field for group in buckets for field in group]
    if len(flattened) != len(set(flattened)):
        return "REJECTED"
    if set(flattened) != set(t["source_fields"]):
        return "REJECTED"
    if any(field in t["source_fields"] for field in t["synthesized_fields"]):
        return "REJECTED"

    loss = t["loss_class"]
    if loss == "Lossless":
        if t["normalized_fields"] or t["narrowed_fields"] or t["widened_fields"] or t["unmapped_fields"] or t["dropped_fields"] or t["synthesized_fields"]:
            return "REJECTED"
        if t["has_conflicts"] or t["preserves_conflicts"]:
            return "REJECTED"
        return "REPRESENTATION_ONLY"
    if loss == "RepresentationOnly":
        if t["narrowed_fields"] or t["widened_fields"] or t["unmapped_fields"] or t["dropped_fields"] or t["synthesized_fields"]:
            return "REJECTED"
        if t["has_conflicts"] or t["preserves_conflicts"]:
            return "REJECTED"
        return "REPRESENTATION_ONLY"
    if loss == "Narrowing":
        return "LOSS_DISCLOSED" if t["narrowed_fields"] else "REJECTED"
    if loss == "Partial":
        return "LOSS_DISCLOSED" if (t["unmapped_fields"] or t["dropped_fields"]) else "REJECTED"
    if loss == "Widening":
        return "REVIEW_REQUIRED" if t["widened_fields"] else "REJECTED"
    if loss == "Ambiguous":
        return "INDETERMINATE" if t["has_conflicts"] else "REJECTED"
    if loss == "ConflictPreserving":
        return "CONFLICT_PRESERVED" if (t["has_conflicts"] and t["preserves_conflicts"]) else "REJECTED"
    if loss == "Unsupported":
        return "UNSUPPORTED"
    return "REJECTED"

def authority_result(a: dict[str, Any], as_of: datetime) -> str:
    if a["instrument_id"] != a["status_instrument_id"] or a["jurisdiction"] != a["status_jurisdiction"]:
        return "REJECTED"
    if a["claimed_matter_applies"] or a["matter_applicability"] not in {"NOT_ASSESSED", "INDETERMINATE"}:
        return "REJECTED"
    if a["claimed_in_force"] and (a["instrument_status"] != "IN_FORCE" or a["source_authority"] != "OFFICIAL"):
        return "REJECTED"
    verified = timestamp(a["verified_at"], "authority.verified_at")
    until = timestamp(a["currentness_valid_until"], "authority.currentness_valid_until")
    if until < verified:
        return "REJECTED"
    if until < verified:
        return "REJECTED"
    if verified > as_of:
        return "INDETERMINATE"
    if until < as_of:
        return "REVIEW_REQUIRED"
    if a["source_authority"] == "UNKNOWN":
        return "INDETERMINATE"
    if a["source_authority"] != "OFFICIAL":
        return "REVIEW_REQUIRED"
    if a["instrument_status"] in {"UNKNOWN", "CONFLICT"}:
        return "INDETERMINATE"
    if a["local_enactment_status"] == "UNKNOWN":
        return "INDETERMINATE"
    if a["instrument_class"] == "ModelLaw" and a["local_enactment_status"] == "NOT_APPLICABLE":
        return "REJECTED"
    if a["reservations_required"] and not a["reservations_recorded"]:
        return "REVIEW_REQUIRED"
    if a["territorial_extension_required"] and not a["territorial_extension_recorded"]:
        return "REVIEW_REQUIRED"
    return "STATUS_REVIEWED"

def classify_case(case: dict[str, Any]) -> dict[str, str]:
    as_of = timestamp(case["as_of"], "as_of")
    return {
        "permission": permission_result(case["permission"], as_of),
        "translation": (
            translation_result(case["translation"])
            if case["translation"]["source_sha256"] == case["permission"]["content_sha256"]
            else "REJECTED"
        ),
        "authority": authority_result(case["authority"], as_of),
    }

def validate_case(case: Any, seen: set[str]) -> dict[str, str]:
    if not isinstance(case, dict):
        raise ContractError("case: object required")
    case_keys = {
        "case_id", "family", "description", "as_of", "permission",
        "translation", "authority", "expected", "claim_ceiling"
    }
    obj(case, case_keys, "case")
    case_id = case["case_id"]
    if not isinstance(case_id, str) or not re.fullmatch(r"LEGAL-TCK-[0-9]{3}", case_id):
        raise ContractError("case_id: invalid")
    if case_id in seen:
        raise ContractError(f"{case_id}: duplicate")
    seen.add(case_id)
    if case["claim_ceiling"] != "LEGAL_INTEROP_TCK_ONLY":
        raise ContractError(f"{case_id}: claim-ceiling promotion")

    p = case["permission"]
    obj(p, {"decision", "source_id", "content_version", "content_sha256", "terms_version", "terms_sha256",
            "operation", "purpose", "deployment_class", "territory", "grant", "terms_current"},
        f"{case_id}.permission")
    digest(p["terms_sha256"], f"{case_id}.permission.terms_sha256")
    digest(p["content_sha256"], f"{case_id}.permission.content_sha256")
    digest(p["content_sha256"], f"{case_id}.permission.content_sha256")
    g = p["grant"]
    obj(g, {"source_id", "content_version", "content_sha256", "terms_version", "terms_sha256",
            "permitted_operations", "permitted_purposes", "permitted_deployment_classes",
            "permitted_territories", "valid_from", "valid_until"}, f"{case_id}.permission.grant")
    digest(g["terms_sha256"], f"{case_id}.permission.grant.terms_sha256")
    digest(g["content_sha256"], f"{case_id}.permission.grant.content_sha256")
    digest(g["content_sha256"], f"{case_id}.permission.grant.content_sha256")
    for key in ("valid_from", "valid_until"):
        timestamp(g[key], f"{case_id}.permission.{key}")

    t = case["translation"]
    obj(t, {"source_profile", "source_version", "source_sha256", "target_profile", "target_version",
            "mapping_version", "mapping_sha256", "target_profile_sha256", "source_fields", "preserved_fields",
            "normalized_fields", "narrowed_fields", "widened_fields", "unmapped_fields",
            "dropped_fields", "synthesized_fields", "loss_class", "has_conflicts",
            "preserves_conflicts", "unknown_collapsed", "qualifier_dropped",
            "reservation_dropped", "timezone_dropped", "namespace_dropped", "invented_mapping",
            "asserted_legal_equivalence", "asserted_authority_equivalence", "mapping_implemented"},
        f"{case_id}.translation")
    digest(t["source_sha256"], f"{case_id}.translation.source_sha256")
    digest(t["mapping_sha256"], f"{case_id}.translation.mapping_sha256")
    digest(t["target_profile_sha256"], f"{case_id}.translation.target_profile_sha256")
    digest(t["target_profile_sha256"], f"{case_id}.translation.target_profile_sha256")

    a = case["authority"]
    obj(a, {"source_authority", "status_source_profile", "status_source_sha256", "instrument_sha256", "instrument_id", "status_instrument_id",
            "instrument_class", "jurisdiction", "status_jurisdiction", "instrument_status",
            "local_enactment_status", "verified_at", "currentness_valid_until",
            "reservations_required", "reservations_recorded", "territorial_extension_required",
            "territorial_extension_recorded", "matter_applicability", "claimed_in_force",
            "claimed_matter_applies"}, f"{case_id}.authority")
    digest(a["status_source_sha256"], f"{case_id}.authority.status_source_sha256")
    digest(a["instrument_sha256"], f"{case_id}.authority.instrument_sha256")
    digest(a["status_source_sha256"], f"{case_id}.authority.status_source_sha256")
    digest(a["instrument_sha256"], f"{case_id}.authority.instrument_sha256")
    timestamp(a["verified_at"], f"{case_id}.authority.verified_at")
    timestamp(a["currentness_valid_until"], f"{case_id}.authority.currentness_valid_until")

    expected = obj(case["expected"], {"permission", "translation", "authority"}, f"{case_id}.expected")
    actual = classify_case(case)
    if actual != expected:
        raise ContractError(f"{case_id}: expected {case['expected']}, actual {actual}")
    return actual

def validate_manifest(manifest: Any) -> dict[str, dict[str, int]]:
    obj(manifest, {"profile", "fixture_notice", "cases"}, "manifest")
    profile = obj(manifest["profile"], {"id", "version", "claim_ceiling"}, "profile")
    if profile != {"id": "LEGAL-INTEROP-TCK-001", "version": "0.1", "claim_ceiling": "LEGAL_INTEROP_TCK_ONLY"}:
        raise ContractError("unsupported profile")
    if manifest["fixture_notice"] != "SYNTHETIC_NO_REAL_LEGAL_CONTENT_OR_PERMISSION_RECEIPTS":
        raise ContractError("synthetic fixture notice required")
    if not isinstance(manifest["cases"], list) or not manifest["cases"]:
        raise ContractError("cases must be non-empty")
    counts = {
        axis: {} for axis in ("permission", "translation", "authority")
    }
    seen: set[str] = set()
    for case in manifest["cases"]:
        result = validate_case(case, seen)
        for axis, value in result.items():
            counts[axis][value] = counts[axis].get(value, 0) + 1
    return counts

def main() -> int:
    try:
        manifest = json.loads(FIXTURE.read_text(encoding="utf-8"))
        counts = validate_manifest(manifest)
    except (OSError, json.JSONDecodeError, ContractError) as exc:
        print(f"LEGAL_INTEROP_TCK_FAIL: {exc}", file=sys.stderr)
        return 1
    print(f"LEGAL_INTEROP_TCK_PASS cases={len(manifest['cases'])}")
    for axis, results in counts.items():
        print(axis.upper() + " " + " ".join(f"{key}={value}" for key, value in sorted(results.items())))
    print("NONCLAIMS: permission opinion, legal equivalence, authority equivalence, matter applicability, compliance")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
