""""Pure reference oracle for issuer-scoped care credential eligibility.

This does NOT authenticate the evidence flags, verify signatures, query Holochain,
or enforce a real side effect. Integrators must provide verified evidence.
""" 
from dataclasses import dataclass
from datetime import datetime, timezone


@dataclass(frozen=True)
class Decision:
    disposition: str
    reasons: tuple[str, ...]


def _time(value):
    if not isinstance(value, str):
        return None
    try:
        t = datetime.fromisoformat(value.replace("Z", "+00:00"))
        return t.astimezone(timezone.utc) if t.tzinfo else None
    except ValueError:
        return None


def _fresh(value, now, max_age, skew):
    t = _time(value)
    if t is None:
        return "TIME_UNKNOWN"
    age = (now - t).total_seconds()
    if age < -skew:
        return "TIME_IN_FUTURE"
    if age > max_age:
        return "TIME_STALE"
    return None


def _strings(value):
    return set(value) if isinstance(value, (list, tuple, set)) and all(
        isinstance(x, str) for x in value
    ) else set()


def evaluate_credential(policy, care, credential, mapping, revocation, now):
    if not isinstance(policy, dict) or not isinstance(now, datetime) or now.tzinfo is None:
        return Decision("INDETERMINATE", ("policy_or_evaluation_time_invalid",))
    if policy.get("requires_credential") is False:
        return Decision("NOT_REQUIRED", ("credential_not_required_by_policy",))
    if policy.get("requires_credential") is not True:
        return Decision("INDETERMINATE", ("credential_requirement_policy_unknown",))

    unknown, bad = [], []
    for name, value in (("care_record", care), ("credential", credential),
                        ("mapping", mapping), ("revocation", revocation)):
        if not isinstance(value, dict):
            unknown.append(name + "_missing")
    if unknown:
        return Decision("INDETERMINATE", tuple(sorted(unknown)))

    record_hash, holder = care.get("action_hash"), care.get("holder_did")
    credential_id, issuer = credential.get("credential_id"), credential.get("issuer_did")
    if not all(isinstance(x, str) and x for x in (record_hash, holder, credential_id, issuer)):
        unknown.append("identity_binding_fields_missing")

    expected = {
        "care_record_action_hash": record_hash,
        "holder_did": holder,
        "issuer_did": issuer,
        "identity_credential_id": credential_id,
    }
    for field, value in expected.items():
        if mapping.get(field) != value:
            bad.append("mapping_" + field + "_mismatch")
    if mapping.get("binding_proof_verified") is not True or not mapping.get("binding_digest"):
        unknown.append("mapping_proof_unverified")

    if credential.get("proof_verification") == "INVALID":
        bad.append("credential_signature_invalid")
    elif credential.get("proof_verification") != "VALID":
        unknown.append("credential_signature_unverified")
    if issuer not in _strings(policy.get("trusted_issuers")):
        bad.append("issuer_not_trusted")
    if credential.get("holder_did") != holder:
        bad.append("credential_holder_mismatch")
    if credential.get("credential_type") not in _strings(policy.get("required_credential_types")):
        bad.append("credential_type_mismatch")
    if policy.get("required_task_scope") not in _strings(credential.get("task_scopes")):
        bad.append("task_scope_mismatch")
    if policy.get("jurisdiction") not in _strings(credential.get("jurisdictions")):
        bad.append("jurisdiction_mismatch")
    if credential.get("verifier_did") not in _strings(policy.get("trusted_verifiers")):
        bad.append("verifier_not_trusted")
    if not credential.get("evidence_digest"):
        unknown.append("credential_evidence_digest_missing")

    skew = int(policy.get("max_future_skew_seconds", 30))
    issue = _time(credential.get("issued_at"))
    if issue is None:
        unknown.append("credential_issue_time_unknown")
    elif (issue - now).total_seconds() > skew:
        unknown.append("credential_issue_time_in_future")
    if credential.get("expires_at") is not None:
        expiry = _time(credential["expires_at"])
        if expiry is None:
            unknown.append("credential_expiry_unknown")
        elif now >= expiry:
            bad.append("credential_expired")

    problem = _fresh(credential.get("verified_at"), now,
                     int(policy.get("max_evidence_age_seconds", 86400)), skew)
    if problem:
        unknown.append("credential_verification_" + problem.lower())

    if revocation.get("issuer_did") != issuer or revocation.get("credential_id") != credential_id:
        unknown.append("revocation_identity_binding_mismatch")
    if revocation.get("proof_verification") != "VALID":
        unknown.append("revocation_proof_unverified")
    if revocation.get("authority_mode") != "issuer_signed_snapshot":
        unknown.append("revocation_source_not_authoritative")
    revision = revocation.get("revision")
    if (not revocation.get("snapshot_digest") or not isinstance(revision, int)
            or isinstance(revision, bool) or revision < 1):
        unknown.append("revocation_snapshot_incomplete")
    problem = _fresh(revocation.get("checked_at"), now,
                     int(policy.get("max_revocation_age_seconds", 300)), skew)
    if problem:
        unknown.append("revocation_" + problem.lower())

    status = revocation.get("status")
    if status == "REVOKED":
        bad.append("credential_revoked")
    elif status == "SUSPENDED":
        end = _time(revocation.get("suspension_end"))
        if end is None:
            unknown.append("suspension_end_unknown")
        elif now < end:
            bad.append("credential_suspended")
        else:
            unknown.append("suspension_elapsed_needs_active_snapshot")
    elif status != "ACTIVE":
        unknown.append("revocation_not_proven_active")

    if bad:
        return Decision("INELIGIBLE", tuple(sorted(set(bad + unknown))))
    if unknown:
        return Decision("INDETERMINATE", tuple(sorted(set(unknown))))
    return Decision("ELIGIBLE", ("current_issuer_bound_evidence_matches_task",))


def evaluate_consent(policy, request, consent, now):
    if not isinstance(policy, dict) or not isinstance(request, dict) or not isinstance(now, datetime) or now.tzinfo is None:
        return Decision("INDETERMINATE", ("policy_request_or_evaluation_time_invalid",))
    if policy.get("consent_required") is False:
        return Decision("NOT_REQUIRED", ("consent_not_required_by_policy",))
    if not isinstance(consent, dict):
        return Decision("INDETERMINATE", ("consent_evidence_missing",))
    bad, unknown = [], []
    if consent.get("proof_verification") != "VALID" or consent.get("currentness_proof_verification") != "VALID":
        unknown.append("consent_proof_or_currentness_unverified")
    if consent.get("authority_mode") != "subject_signed_current_snapshot":
        unknown.append("consent_source_not_authoritative")
    for field in ("subject_did", "resource_id", "purpose", "data_class"):
        if consent.get(field) != request.get(field):
            bad.append("consent_" + field + "_mismatch")
    if consent.get("grantee_did") != request.get("provider_did"):
        bad.append("consent_grantee_mismatch")
    if consent.get("status") == "REVOKED":
        bad.append("consent_revoked")
    elif consent.get("status") != "ACTIVE":
        unknown.append("consent_not_proven_active")
    if _fresh(consent.get("checked_at"), now,
              int(policy.get("max_consent_age_seconds", 300)),
              int(policy.get("max_future_skew_seconds", 30))):
        unknown.append("consent_stale_or_time_unknown")
    start, end = _time(consent.get("valid_from")), _time(consent.get("expires_at"))
    if start is None or end is None:
        unknown.append("consent_validity_window_unknown")
    elif now < start or now >= end:
        bad.append("consent_outside_validity_window")
    if not consent.get("consent_digest"):
        unknown.append("consent_digest_missing")
    if bad:
        return Decision("INELIGIBLE", tuple(sorted(set(bad + unknown))))
    if unknown:
        return Decision("INDETERMINATE", tuple(sorted(set(unknown))))
    return Decision("ELIGIBLE", ("exact_subject_grantee_scope_consent",))


def combine(credential_decision, consent_decision):
    decisions = (credential_decision, consent_decision)
    if any(d.disposition == "INELIGIBLE" for d in decisions):
        return Decision("INELIGIBLE", ("one_or_more_gates_denied",))
    if any(d.disposition == "INDETERMINATE" for d in decisions):
        return Decision("INDETERMINATE", ("one_or_more_gates_unknown",))
    return Decision("ELIGIBLE", ("independent_gates_satisfied",))


def effect_action(decision):
    return {"ELIGIBLE": "ALLOW", "INELIGIBLE": "BLOCK",
            "INDETERMINATE": "HOLD", "NOT_REQUIRED": "ALLOW"}.get(
                decision.disposition, "HOLD")
