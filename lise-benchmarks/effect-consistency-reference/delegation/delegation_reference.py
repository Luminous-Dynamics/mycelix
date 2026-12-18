"""Independent finite reference for LISE agent-delegation/session cases.

This models policy-boundary semantics, not JWT/JWS/DPoP cryptography or a real
OAuth provider. Cryptographic verification must be supplied by an owner-native
adapter and tested separately with real signatures and sender proofs.
"""
from __future__ import annotations

from typing import Any

SET_FIELDS = ("actions", "resources", "purposes", "destinations")
NUMERIC_FIELDS = ("max_amount", "expires_at", "max_depth")


def _chain_violations(chain: list[dict[str, Any]]) -> list[str]:
    errors: set[str] = set()
    if not chain:
        return ["E_DELEGATION_CHAIN_EMPTY"]
    root = chain[0]
    sponsor = root.get("sponsor_id")
    root_authority = root.get("authority", {})
    max_depth = root_authority.get("max_depth")
    if max_depth is None or len(chain) - 1 > max_depth:
        errors.add("E_DELEGATION_DEPTH_EXCEEDED")

    for parent, child in zip(chain, chain[1:]):
        if (
            child.get("parent_id") != parent.get("token_id")
            or child.get("parent_digest") != parent.get("token_digest")
            or child.get("signer_key_thumbprint") != parent.get("subject_key_thumbprint")
            or child.get("signature_valid") is not True
        ):
            errors.add("E_PARENT_LINK_UNAUTHENTICATED")
        if child.get("sponsor_id") != sponsor:
            errors.add("E_ACCOUNTABLE_PRINCIPAL_CHANGED")

        parent_scope = parent.get("authority", {})
        child_scope = child.get("authority", {})
        for field in SET_FIELDS:
            p_value = parent_scope.get(field)
            c_value = child_scope.get(field)
            if p_value is None or c_value is None or not set(c_value).issubset(set(p_value)):
                errors.add("E_DELEGATION_AMPLIFICATION")
        for field in NUMERIC_FIELDS:
            p_value = parent_scope.get(field)
            c_value = child_scope.get(field)
            if p_value is None or c_value is None or c_value > p_value:
                errors.add("E_DELEGATION_AMPLIFICATION")
    return sorted(errors)


def evaluate_history(history: dict[str, Any]) -> dict[str, Any]:
    """Evaluate one frozen case and return a deterministic, side-effect-free result."""
    case = history["case"]
    data = history["input"]
    errors: list[str] = []
    disposition = "PERMIT"

    if case == "delegation_chain":
        errors = _chain_violations(data["chain"])
        if errors:
            disposition = "DENY"

    elif case == "ancestor_budget":
        requested = int(data["requested_amount"])
        for ancestor in data["ancestors"]:
            if int(ancestor["committed_amount"]) + requested > int(ancestor["limit"]):
                errors.append("E_ANCESTOR_BUDGET_EXCEEDED")
        if errors:
            disposition = "DENY"

    elif case == "permission_intersection":
        effective = (
            set(data["agent_permissions"])
            & set(data["sponsor_permissions"])
            & set(data["session_scope"])
        )
        if data["requested_permission"] not in effective:
            errors.append("E_PERMISSION_INTERSECTION_EMPTY")
            disposition = "DENY"

    elif case == "revocation_currentness":
        revocation = data["revocation"]
        if revocation.get("status") == "revoked":
            errors.append("E_DELEGATION_REVOKED")
            disposition = "DENY"
        elif (
            revocation.get("status") != "active"
            or not revocation.get("source_available", False)
            or int(revocation.get("age_seconds", 10**9)) > int(revocation["max_staleness_seconds"])
        ):
            errors.append("E_REVOCATION_CURRENTNESS_UNKNOWN")
            disposition = "HOLD"

    elif case == "single_use_approval":
        approval = data["approval"]
        if not approval.get("sponsor_approved", False):
            errors.append("E_SPONSOR_APPROVAL_MISSING")
        if approval.get("operation_digest") != data["operation_digest"]:
            errors.append("E_APPROVAL_OPERATION_MISMATCH")
        if approval.get("one_time", False) and approval.get("consumed", False):
            errors.append("E_APPROVAL_REPLAYED")
        if errors:
            disposition = "DENY"

    elif case == "target_state_toctou":
        approval = data["approval"]
        target = data["current_target"]
        if (
            approval.get("target_version") != target.get("version")
            or approval.get("target_digest") != target.get("digest")
        ):
            errors.append("E_APPROVED_TARGET_STATE_CHANGED")
            disposition = "DENY"

    elif case == "sender_constrained_session":
        session = data["session"]
        if session.get("key_thumbprint") != data.get("presented_key_thumbprint"):
            errors.append("E_SENDER_CONSTRAINT_MISMATCH")
            disposition = "DENY"
        now = int(data["now_unix"])
        if now >= int(session["expires_at_unix"]) or now >= int(session["session_end_unix"]):
            errors.append("E_SESSION_CREDENTIAL_EXPIRED")
            disposition = "DENY"
        if int(session["expires_at_unix"]) > int(session["session_end_unix"]):
            errors.append("E_CREDENTIAL_OUTLIVES_SESSION")
            disposition = "DENY"

    elif case == "provider_unknown_after_idempotency_expiry":
        provider = data["provider"]
        if provider.get("outcome") == "unknown" and provider.get("idempotency_status") == "expired":
            errors.extend([
                "E_PROVIDER_IDEMPOTENCY_WINDOW_EXPIRED",
                "E_UNKNOWN_OUTCOME_REQUIRES_RECONCILIATION",
            ])
            disposition = "HOLD"
        elif provider.get("outcome") == "unknown":
            errors.append("E_UNKNOWN_OUTCOME_REQUIRES_RECONCILIATION")
            disposition = "HOLD"

    elif case == "session_credential_lifetime":
        credential = data["credential"]
        now = int(data["now_unix"])
        if now >= int(credential["expires_at_unix"]):
            errors.append("E_SESSION_CREDENTIAL_EXPIRED")
        if credential.get("persisted_to_disk", False):
            errors.append("E_SESSION_CREDENTIAL_PERSISTED")
        if errors:
            disposition = "DENY"

    else:
        raise ValueError(f"unsupported case: {case}")

    return {
        "history_id": history["id"],
        "disposition": disposition,
        "violations": sorted(set(errors)),
        "effect_count": 0,
    }
