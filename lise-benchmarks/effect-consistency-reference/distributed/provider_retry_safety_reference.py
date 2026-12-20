"""Provider lookup and retry-safety reference for LISE P14-P21.

Pure synthetic policy mapping. It does not call a provider or prove any live
provider contract. A provider-reported result remains provider-reported only.
"""
from __future__ import annotations

from typing import Any


def evaluate(history: dict[str, Any]) -> dict[str, Any]:
    data = history["input"]
    case_id = history["id"]

    def result(
        disposition: str,
        retry_action: str,
        reservation: str,
        effect_claim: str,
        reason_code: str,
        mutation_admitted: bool = False,
    ) -> dict[str, Any]:
        return {
            "history_id": case_id,
            "disposition": disposition,
            "retry_action": retry_action,
            "reservation": reservation,
            "effect_claim": effect_claim,
            "reason_code": reason_code,
            "mutation_admitted": mutation_admitted,
        }

    if (
        data["logical_operation_id_matches"] is not True
        or data["retry_fingerprint_matches"] is not True
    ):
        return result(
            "CONFLICT_HOLD",
            "NO_RETRY",
            "HELD",
            "NONE",
            "E_OPERATION_IDENTITY_OR_FINGERPRINT_MISMATCH",
        )

    if data["lookup_kind"] == "record" and data["lookup_status"] == "applied":
        if (
            data["lookup_fingerprint_matches"] is True
            and data["provider_effect_id"] is not None
        ):
            return result(
                "PROVIDER_REPORTED_APPLIED",
                "NO_RETRY",
                "CONSUMED",
                "PROVIDER_REPORTED_ONLY",
                "E_EXACT_PROVIDER_RECORD_REPORTS_OPERATION",
            )
        return result(
            "CONFLICT_HOLD",
            "NO_RETRY",
            "HELD",
            "NONE",
            "E_PROVIDER_RECORD_BINDING_MISMATCH",
        )

    if data["lookup_kind"] != "record" or data["lookup_status"] in {
        "pending",
        "unknown",
    }:
        return result(
            "UNKNOWN_HOLD",
            "NO_RETRY",
            "HELD",
            "NONE",
            "E_OPERATION_OUTCOME_NOT_RECONCILED",
        )

    if data["lookup_status"] == "not_found":
        safe_retry = all(
            (
                data["provider_idempotency_contract"] == "QUALIFIED",
                data["concurrent_duplicate_behavior"] == "COALESCE_SAME_OPERATION",
                data["provider_scope_matches"],
                data["key_retention_valid"],
                data["first_attempt_key_bound"],
                data["retry_key_same_as_first"],
                data["lookup_consistency"] == "strong",
                data["inflight_bound_closed"],
                data["terminal_no_effect_certificate"],
                data["delivery_fence_closed"],
                not data["late_commit_possible"],
            )
        )
        if safe_retry:
            return result(
                "SAFE_RETRY_SAME_KEY",
                "RETRY_SAME_KEY",
                "RESERVED",
                "NONE",
                "E_CERTIFIED_NO_EFFECT_AND_DELIVERY_FENCE",
                mutation_admitted=True,
            )
        return result(
            "UNKNOWN_HOLD",
            "NO_RETRY",
            "HELD",
            "NONE",
            "E_NOT_FOUND_IS_NOT_CERTIFIED_NO_EFFECT",
        )

    raise ValueError(f"unsupported provider lookup state: {data['lookup_status']}")
