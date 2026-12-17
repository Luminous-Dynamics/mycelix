"""Exact resolution of measurement packages against a frozen obligation registry.

Resolution is a semantic reference check, not legal applicability, source identity,
measurement truth, or compliance. Unsupported evaluator paths are explicit.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def resolve_obligation_binding(package: dict[str, Any], registry_path: Path) -> dict[str, Any]:
    binding = package.get("obligation_binding")
    measurement = package.get("measurement") or {}
    reference = measurement.get("service_obligation_ref")
    if not isinstance(binding, dict):
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "MISSING_OBLIGATION_BINDING"}

    required = ("profile_id", "profile_sha256", "obligation_id", "scope_level")
    if any(not isinstance(binding.get(key), str) or not binding[key] for key in required):
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "INCOMPLETE_OBLIGATION_BINDING"}

    try:
        raw = registry_path.read_bytes()
        profile = json.loads(raw)
    except (OSError, json.JSONDecodeError):
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "OBLIGATION_REGISTRY_UNAVAILABLE_OR_INVALID"}

    actual_digest = hashlib.sha256(raw).hexdigest()
    if binding["profile_id"] != profile.get("profile_id"):
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "STALE_OR_UNKNOWN_PROFILE_ID"}
    if binding["profile_sha256"] != actual_digest:
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "OBLIGATION_PROFILE_DIGEST_MISMATCH"}

    registry = {item.get("obligation_id"): item for item in profile.get("obligations", [])}
    obligation_id = binding["obligation_id"]
    obligation = registry.get(obligation_id)
    if obligation is None:
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "UNKNOWN_OBLIGATION_ID"}
    if reference != obligation_id:
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "OBLIGATION_REFERENCE_MISMATCH"}
    if measurement.get("metric_code") != obligation.get("metric"):
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "OBLIGATION_METRIC_MISMATCH"}

    contract = obligation.get("measurement_contract")
    if not isinstance(contract, dict):
        return {
            "status": "RESOLVED", "evaluation_status": "UNSUPPORTED",
            "reason": "NO_MEASUREMENT_CONTRACT_FOR_OBLIGATION",
            "obligation_id": obligation_id, "profile_id": profile["profile_id"],
            "profile_sha256": actual_digest, "scope_level": binding["scope_level"],
        }
    if measurement.get("unit") != contract.get("unit"):
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "OBLIGATION_UNIT_MISMATCH"}
    allowed_scopes = contract.get("allowed_scope_levels", [])
    if allowed_scopes and binding["scope_level"] not in allowed_scopes:
        return {"status": "BLOCKED", "evaluation_status": "NOT_EVALUATED", "reason": "OBLIGATION_SPATIAL_AGGREGATION_MISMATCH"}

    evaluator = contract.get("evaluator_key")
    supported = evaluator in {"minimum_threshold", "elapsed_target"}
    return {
        "status": "RESOLVED",
        "evaluation_status": "SUPPORTED_NOT_EVALUATED" if supported else "UNSUPPORTED",
        "reason": "EXACT_PROFILE_OBLIGATION_METRIC_UNIT_AND_SCOPE_BOUND",
        "obligation_id": obligation_id,
        "profile_id": profile["profile_id"],
        "profile_sha256": actual_digest,
        "scope_level": binding["scope_level"],
        "evaluator_key": evaluator,
    }
