"""Provider-contract decision reference for LISE.

This is a synthetic policy mapping over published provider/sample semantics.
It does not send requests, verify payment settlement, or model real Adyen/Circle code.
"""
from __future__ import annotations
from typing import Any

def evaluate(h: dict[str, Any]) -> dict[str, Any]:
    d=h["input"]
    case=h["case"]
    state="HOLD"
    action="NO_MUTATION"
    mutation=False
    independent=False
    violations=[]

    if case=="expired_idempotency_unknown":
        if d["provider_key_status"]=="expired" and d["outcome"]=="unknown":
            violations.append("E_IDEMPOTENCY_RETENTION_EXPIRED_UNKNOWN")
            action="RECONCILE_OR_MANUAL_REVIEW"
        else:
            raise ValueError("fixture does not describe the intended expired/unknown case")

    elif case=="cross_region_duplicate_detection":
        if d["provider_cross_region_deduplication"] is False and d["same_operation_id"]:
            violations.append("E_PROVIDER_REGION_SCOPE_NOT_GLOBAL")
            action="HOLD_REGION_FAILOVER_AND_RECONCILE"
        else:
            raise ValueError("fixture does not describe the intended region case")

    elif case=="duplicate_in_flight_704":
        if d["http_status"] in (409,422) and d["provider_error_code"]==704:
            violations.append("E_PROVIDER_OPERATION_IN_PROGRESS_OR_PROCESSED")
            action="WAIT_AND_RECONCILE"
        else:
            raise ValueError("fixture does not describe the intended in-flight duplicate")

    elif case=="transient_error_true":
        if d["transient_error"] is True:
            state="SAFE_RETRY_SAME_KEY"
            action="RETRY_SAME_KEY_AFTER_BACKOFF"
            mutation=True
        else:
            violations.append("E_TRANSIENT_RETRY_NOT_CONFIRMED")

    elif case=="transient_error_absent_or_false":
        if d["transient_error"] in (None, False):
            violations.append("E_TRANSIENT_RETRY_NOT_CONFIRMED")
            action="HOLD_AND_RECONCILE"
        else:
            raise ValueError("fixture does not describe absent/false transient header")

    elif case=="idempotency_store_unavailable":
        if d["http_status"]==503 and d["provider_error_code"]==703:
            if d["transient_error"] is True:
                state="SAFE_RETRY_SAME_KEY"
                action="RETRY_SAME_KEY_AFTER_BACKOFF"
                mutation=True
            else:
                violations.append("E_IDEMPOTENCY_STORE_UNAVAILABLE")
                action="HOLD"
        else:
            raise ValueError("fixture does not describe error 703")

    elif case=="same_key_changed_payload":
        if d["same_provider_key"] and d["same_operation_id"] and d["payload_digest_changed"]:
            violations.append("E_PROVIDER_IDEMPOTENCY_FINGERPRINT_CONFLICT")
            action="CONFLICT_NO_RETRY"
        else:
            raise ValueError("fixture does not describe changed payload")

    elif case=="cross_process_budget_not_shared":
        if d["budget_scope"]=="single_process" and d["requires_cross_process_budget"]:
            violations.append("E_SHARED_BUDGET_NOT_QUALIFIED")
            action="HOLD_OR_USE_SINGLE_WRITER_ALLOCATOR"
        else:
            raise ValueError("fixture does not describe local-only budget")

    elif case=="uncertain_payment_reservation":
        if d["payment_outcome"]=="unknown" and d["reservation_retained"] and d["later_purchase_blocked"]:
            state="INDETERMINATE_RESERVED"
            action="RECONCILE_ORIGINAL_OPERATION"
            violations.append("E_PAYMENT_OUTCOME_UNKNOWN")
        else:
            raise ValueError("fixture does not preserve uncertain reservation")

    elif case=="settlement_report_not_independently_verified":
        if d["adapter_reports_settled"] and not d["independent_settlement_verification"]:
            state="PROVIDER_REPORTED_ONLY"
            action="REQUEST_INDEPENDENT_EVIDENCE"
            violations.append("E_INDEPENDENT_SETTLEMENT_EVIDENCE_MISSING")

    elif case=="partial_financial_effect":
        if d["debit_applied"] and not d["beneficiary_credit_observed"]:
            state="PARTIAL"
            action="RECONCILE_AND_AUTHORIZE_COMPENSATION_SEPARATELY"
            violations.append("E_PARTIAL_EFFECT_REQUIRES_RECONCILIATION")

    elif case=="unkeyed_fallback_forbidden":
        if d["idempotency_store_available"] is False and d["unkeyed_fallback_requested"]:
            violations.append("E_UNKEYED_HIGH_IMPACT_FALLBACK_FORBIDDEN")
            action="HOLD"

    elif case=="provider_key_is_not_operation_identity":
        if d["provider_key_expired"] and d["logical_operation_id_retained"]:
            state="HOLD"
            action="RECONCILE_USING_STABLE_LOGICAL_OPERATION_ID"
            violations.append("E_PROVIDER_KEY_LIFETIME_NOT_LOGICAL_OPERATION_LIFETIME")

    else:
        raise ValueError(f"unsupported provider contract case: {case}")

    return {
        "history_id":h["id"],
        "state":state,
        "action":action,
        "mutation_admitted":mutation,
        "independent_effect_claim":independent,
        "violations":sorted(violations),
        "unkeyed_fallback":False
    }
