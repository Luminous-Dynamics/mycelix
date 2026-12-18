"""Read-only AuthZEN PEP/effect-boundary conformance reference.

This models a LISE mapping profile over AuthZEN Authorization API 1.0.
It does not implement HTTP, PDP authentication, signatures, or real effectuation.
"""
from __future__ import annotations
from typing import Any

def evaluate(case: dict[str, Any]) -> dict[str, Any]:
    req=case["request"]
    pdp=case["pdp"]
    owner=case["owner"]
    provider=case["provider"]
    errors=[]
    request_id=req.get("request_id")
    response_id=pdp.get("request_id")

    if not request_id or response_id != request_id:
        errors.append("E_AUTHZEN_REQUEST_ID_MISMATCH")
        state="HOLD"
    elif pdp.get("http_status") != 200 or not isinstance(pdp.get("decision"), bool):
        errors.append("E_AUTHZEN_EVALUATION_UNAVAILABLE_OR_INVALID")
        state="HOLD"
    elif pdp["decision"] is False:
        if pdp.get("requestable_denial", False):
            errors.append("E_REQUESTABLE_DENIAL_IS_NOT_ALLOW")
        else:
            errors.append("E_AUTHZEN_DENY")
        state="DENIED"
    elif req.get("operation_id") != owner.get("operation_id"):
        errors.append("E_OPERATION_ID_BINDING_MISMATCH")
        state="DENIED"
    elif req.get("operation_digest") != owner.get("approved_operation_digest"):
        errors.append("E_EXACT_OPERATION_BINDING_MISMATCH")
        state="DENIED"
    elif req.get("target_revision") != owner.get("current_target_revision"):
        errors.append("E_TARGET_REVISION_CHANGED")
        state="DENIED"
    elif req.get("authority_generation") != owner.get("current_authority_generation"):
        errors.append("E_AUTHORITY_EPOCH_STALE")
        state="DENIED"
    elif not owner.get("capability_current", False):
        errors.append("E_OWNER_CAPABILITY_NOT_CURRENT")
        state="DENIED"
    elif any(o not in case.get("supported_mandatory_obligations", []) for o in pdp.get("mandatory_obligations", [])):
        errors.append("E_UNSUPPORTED_MANDATORY_OBLIGATION")
        state="HOLD"
    elif not provider.get("generation_acknowledged", False) or provider.get("active_generation") != req.get("authority_generation"):
        errors.append("E_PROVIDER_FENCE_NOT_CURRENT")
        state="HOLD"
    elif provider.get("outcome") == "unknown":
        errors.append("E_UNKNOWN_PROVIDER_OUTCOME_NO_RETRY")
        state="HOLD"
    elif provider.get("outcome") == "applied":
        if not case.get("independent_observation", False):
            errors.append("E_INDEPENDENT_OBSERVATION_MISSING")
            state="PROVIDER_REPORTED_ONLY"
        else:
            state="OBSERVED_OUTCOME_PENDING_6140_QUALIFIER"
    elif provider.get("outcome") == "not_attempted":
        state="AUTHORIZED_NOT_ATTEMPTED"
    else:
        errors.append("E_PROVIDER_OUTCOME_UNSUPPORTED")
        state="HOLD"

    return {
        "history_id":case["id"],
        "state":state,
        "violations":sorted(errors),
        "operation_id":req.get("operation_id"),
        "request_id":request_id,
        "mutation_authorized":state in {"PROVIDER_REPORTED_ONLY","OBSERVED_OUTCOME_PENDING_6140_QUALIFIER","AUTHORIZED_NOT_ATTEMPTED"},
        "independent_effect_claim":state=="OBSERVED_OUTCOME_PENDING_6140_QUALIFIER"
    }
