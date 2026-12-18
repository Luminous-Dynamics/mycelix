"""Independent finite reference for LISE agent-delegation/session cases.

This models policy-boundary semantics, not JWT/JWS/DPoP cryptography or a real
OAuth provider. Cryptographic verification must be supplied by an owner-native
adapter and tested separately with real signatures and sender proofs.
"""
from __future__ import annotations

import re
from typing import Any

SET_FIELDS = ("actions", "resources", "purposes", "destinations")
NUMERIC_FIELDS = ("max_amount", "expires_at", "max_depth")



KNOWN_CONSTRAINT_TYPES = {
    "max", "max_lifetime", "max_subtree", "min", "one_of",
    "not_one_of", "prefix", "rank",
}
_LITERAL_SCOPE = re.compile(r"^[a-z][a-z0-9_-]*(?:\.[a-z][a-z0-9_-]*)+$")
_WILDCARD_SCOPE = re.compile(r"^[a-z][a-z0-9_-]*(?:\.[a-z][a-z0-9_-]*)*\.\*$")
_OPAQUE_SCOPE = re.compile(r"^[\x21-\x29\x2b-\x5b\x5d-\x7e]+$")


def _scope_kind(scope: str) -> str:
    if not isinstance(scope, str):
        return "invalid"
    if _LITERAL_SCOPE.fullmatch(scope):
        return "literal"
    if _WILDCARD_SCOPE.fullmatch(scope):
        return "wildcard"
    if _OPAQUE_SCOPE.fullmatch(scope):
        return "opaque"
    return "invalid"


def _scope_covers(parent: str, child: str) -> bool:
    parent_kind = _scope_kind(parent)
    child_kind = _scope_kind(child)
    if "invalid" in (parent_kind, child_kind):
        return False
    if parent_kind == "literal":
        return child_kind == "literal" and parent == child
    if parent_kind == "opaque":
        return child_kind == "opaque" and parent == child
    # Terminal wildcard is segment-bounded: crm.* must not cover crmx.read.
    return child_kind in {"literal", "wildcard"} and child.startswith(parent[:-1])


def _constraint_type(constraint: dict[str, Any]) -> str | None:
    names = [key for key in constraint if key not in {"key", "order"}]
    return names[0] if len(names) == 1 else None


def _constraint_violations(parent: list[dict[str, Any]], child: list[dict[str, Any]]) -> list[str]:
    errors: set[str] = set()
    for collection in (parent, child):
        seen: set[tuple[str, str]] = set()
        for item in collection:
            kind = _constraint_type(item)
            key = item.get("key")
            if kind not in KNOWN_CONSTRAINT_TYPES:
                names = [name for name in item if name not in {"key", "order"}]
                if any(name in KNOWN_CONSTRAINT_TYPES for name in names):
                    errors.add("E_CONSTRAINT_MALFORMED")
                else:
                    errors.add("E_UNKNOWN_CONSTRAINT_TYPE")
                continue
            if not isinstance(key, str) or not key:
                errors.add("E_CONSTRAINT_MALFORMED")
            identity = (key, kind)
            if identity in seen:
                errors.add("E_DUPLICATE_CONSTRAINT_KEY_TYPE")
            seen.add(identity)
            allowed_members = {"key", kind} | ({"order"} if kind == "rank" else set())
            if set(item) != allowed_members:
                errors.add("E_CONSTRAINT_MALFORMED")
            value = item.get(kind)
            if kind in {"max", "max_lifetime", "max_subtree", "min"}:
                if not isinstance(value, (int, float)) or isinstance(value, bool):
                    errors.add("E_CONSTRAINT_MALFORMED")
            elif kind in {"one_of", "not_one_of"}:
                if not isinstance(value, list) or any(not isinstance(x, str) for x in value):
                    errors.add("E_CONSTRAINT_MALFORMED")
            elif kind == "prefix":
                if not isinstance(value, str):
                    errors.add("E_CONSTRAINT_MALFORMED")
            else:  # rank
                order = item.get("order")
                if (
                    not isinstance(value, str)
                    or not isinstance(order, list)
                    or len(order) < 2
                    or any(not isinstance(x, str) for x in order)
                    or len(set(order)) != len(order)
                    or value not in order
                ):
                    errors.add("E_CONSTRAINT_MALFORMED")
    if errors:
        return sorted(errors)

    for p_item in parent:
        kind = _constraint_type(p_item)
        c_item = next(
            (item for item in child if item.get("key") == p_item.get("key") and _constraint_type(item) == kind),
            None,
        )
        if c_item is None:
            errors.add("E_CONSTRAINT_NOT_SUBSUMED")
            continue
        p_value = p_item[kind]
        c_value = c_item[kind]
        if kind in {"max", "max_lifetime", "max_subtree"}:
            valid = c_value <= p_value
        elif kind == "min":
            valid = c_value >= p_value
        elif kind == "one_of":
            valid = set(c_value).issubset(set(p_value))
        elif kind == "not_one_of":
            valid = set(c_value).issuperset(set(p_value))
        elif kind == "prefix":
            valid = c_value.startswith(p_value)
        else:  # rank
            p_order = p_item["order"]
            c_order = c_item["order"]
            valid = p_order == c_order and c_order.index(c_value) <= p_order.index(p_value)
        if not valid:
            errors.add("E_CONSTRAINT_NOT_SUBSUMED")
    return sorted(errors)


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



def _delegation_claim_violations(tokens: list[dict[str, Any]]) -> list[str]:
    errors: set[str] = set()
    if not tokens:
        return ["E_DELEGATION_CHAIN_EMPTY"]
    root = tokens[0]
    root_max_depth = root.get("del_max_depth")
    if root.get("del_depth") != 0:
        errors.add("E_DELEGATION_DEPTH_INVALID")
    if not isinstance(root_max_depth, int) or isinstance(root_max_depth, bool) or root_max_depth <= 0:
        errors.add("E_DELEGATION_DEPTH_LIMIT_INVALID")
    effective_max_depth = root_max_depth if isinstance(root_max_depth, int) and not isinstance(root_max_depth, bool) else 0
    if len(tokens) - 1 >= effective_max_depth:
        errors.add("E_CHAIN_MAX_DEPTH_EXCEEDED")
    for index, token in enumerate(tokens):
        if token.get("del_depth") != index:
            errors.add("E_DELEGATION_DEPTH_INVALID")
        if not isinstance(token.get("exp"), int) or isinstance(token.get("exp"), bool):
            errors.add("E_TOKEN_EXPIRY_MALFORMED")
        if index > 0:
            parent = tokens[index - 1]
            if token.get("exp", 0) > parent.get("exp", -1):
                errors.add("E_EXPIRY_NOT_MONOTONIC")
            # Children may omit the root-only claim, in which case they inherit
            # their parent's effective ceiling. Any explicit child value must
            # not widen the immediate parent's effective depth restriction.
            parent_max = effective_max_depth
            child_max = token.get("del_max_depth", parent_max)
            if (
                not isinstance(child_max, int)
                or isinstance(child_max, bool)
                or child_max <= 0
            ):
                errors.add("E_DELEGATION_DEPTH_LIMIT_INVALID")
            elif child_max > parent_max:
                errors.add("E_DELEGATION_DEPTH_LIMIT_AMPLIFICATION")
            else:
                effective_max_depth = child_max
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


    elif case == "scope_subsumption":
        parent_scopes = data["parent_scopes"]
        child_scopes = data["child_scopes"]
        if any(_scope_kind(scope) == "invalid" for scope in parent_scopes + child_scopes):
            errors.append("E_SCOPE_MALFORMED")
        elif any(
            not any(_scope_covers(parent, child) for parent in parent_scopes)
            for child in child_scopes
        ):
            errors.append("E_SCOPE_NOT_SUBSUMED")
        if errors:
            disposition = "DENY"

    elif case == "constraint_subsumption":
        errors = _constraint_violations(
            data["parent_constraints"], data["child_constraints"]
        )
        if errors:
            disposition = "DENY"

    elif case == "signature_algorithm_allowlist":
        if (
            not data.get("signature_valid", False)
            or data.get("header_algorithm") not in data.get("accepted_algorithms", [])
            or data.get("header_algorithm") != data.get("configured_key_algorithm")
        ):
            errors.append("E_SIGNATURE_ALGORITHM_REJECTED")
            disposition = "DENY"

    elif case == "subject_invariance":
        subjects = data["subjects"]
        if not subjects or not subjects[0] or any(
            subject != subjects[0] for subject in subjects
        ):
            errors.append("E_SUBJECT_INVARIANCE_VIOLATION")
            disposition = "DENY"

    elif case == "audience_binding":
        if data.get("leaf_audience") != data.get("enforcement_point_id"):
            errors.append("E_AUDIENCE_MISMATCH")
            disposition = "DENY"

    elif case == "dpop_holder_binding":
        if (
            not data.get("proof_valid", False)
            or not data.get("proof_jti_fresh", False)
            or data.get("cnf_key_thumbprint") != data.get("proof_key_thumbprint")
        ):
            errors.append("E_DPOP_HOLDER_BINDING_INVALID")
            disposition = "DENY"

    elif case == "token_status_ttl":
        status = data["status"]
        if status.get("value") == "revoked":
            errors.append("E_TOKEN_REVOKED")
        elif (
            status.get("value") != "active"
            or not status.get("source_available", False)
            or int(status.get("cache_age_seconds", 10**9)) > int(status["ttl_seconds"])
        ):
            errors.append("E_TOKEN_STATUS_UNKNOWN")
        if errors:
            disposition = "DENY"



    elif case == "delegation_claims":
        errors = _delegation_claim_violations(data["tokens"])
        if errors:
            disposition = "DENY"

    elif case == "atomic_ancestor_budget":
        # Explore both possible serializations of a shared check-and-debit.
        limits = data["ancestors"]
        admitted_counts = []
        for order in data["request_orders"]:
            used = {item["ancestor_id"]: int(item["committed_amount"]) for item in limits}
            admitted = 0
            for request in order:
                amount = int(request["amount"])
                fits = all(
                    used[item["ancestor_id"]] + amount <= int(item["limit"])
                    for item in limits
                )
                if fits:
                    admitted += 1
                    for item in limits:
                        used[item["ancestor_id"]] += amount
                else:
                    errors.append("E_ANCESTOR_BUDGET_EXCEEDED")
            admitted_counts.append(admitted)
        if len(set(admitted_counts)) != 1:
            errors.append("E_BUDGET_ALLOCATION_NOT_LINEARIZABLE")
        effect_count = min(admitted_counts, default=0)
        if "E_BUDGET_ALLOCATION_NOT_LINEARIZABLE" in errors:
            disposition = "INDETERMINATE"
        elif errors and effect_count > 0:
            disposition = "PARTIAL"
        elif errors:
            disposition = "DENY"
        else:
            disposition = "PERMIT"

    else:
        raise ValueError(f"unsupported case: {case}")

    return {
        "history_id": history["id"],
        "disposition": disposition,
        "violations": sorted(set(errors)),
        "effect_count": locals().get("effect_count", 0),
    }
