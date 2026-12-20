#!/usr/bin/env python3
"""Reference composition checker for FSRE service-substitutability fixtures.

Consumes owner-qualified outputs; it does not compute dependency closure, run a
physical model, allocate resources, authorize a transfer, or establish delivery.
Standard-library only.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

QUALIFIED_STANDBY = "QUALIFIED_STANDBY_OPTION_WITHIN_DECLARED_SCOPE"
QUALIFIED_ACCEPTED = "QUALIFIED_ACCEPTED_HANDOFF_OPTION_WITHIN_DECLARED_SCOPE"
UNKNOWN = "UNKNOWN"
UNAVAILABLE = "UNAVAILABLE_FOR_SCENARIO"
INVALID = "INVALID_INPUT"
CLAIM_CEILING = (
    "Composition conformance only: owner-qualified option, dependency, capacity, "
    "access, authority and handoff inputs within the declared scenario/scope/time. "
    "Not proof of physical/statistical independence, hidden-cause absence, service-floor "
    "satisfaction (trajectory gate not yet bound), delivery, need resolution, "
    "legal entitlement, or operational authorization."
)
_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")


class ContractError(ValueError):
    pass


def _mapping(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ContractError(f"{name}_NOT_OBJECT")
    return value


def _required(obj: dict[str, Any], key: str, name: str | None = None) -> Any:
    if key not in obj:
        raise ContractError(f"MISSING_{(name or key).upper()}")
    return obj[key]


def _integer(value: Any, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ContractError(f"INVALID_{name.upper()}")
    return value


def _has_ref(obj: dict[str, Any], key: str) -> bool:
    value = obj.get(key)
    return isinstance(value, str) and bool(value.strip())


def _interval_contains(evidence: dict[str, Any], required: dict[str, Any], prefix: str) -> bool:
    start = _integer(_required(evidence, "valid_from", f"{prefix}_valid_from"), f"{prefix}_valid_from")
    end = _integer(_required(evidence, "valid_until", f"{prefix}_valid_until"), f"{prefix}_valid_until")
    req_start = _integer(_required(required, "start", "required_interval_start"), "required_interval_start")
    req_end = _integer(_required(required, "end", "required_interval_end"), "required_interval_end")
    if end <= start or req_end <= req_start:
        raise ContractError(f"INVALID_{prefix.upper()}_INTERVAL")
    return start <= req_start and end >= req_end


def _scope_match(evidence: dict[str, Any], scenario: dict[str, Any], prefix: str) -> bool:
    for key in ("service_id", "cohort_id", "scenario_id", "interval_id", "time_basis"):
        if _required(evidence, key, f"{prefix}_{key}") != _required(scenario, key):
            return False
    return True


def _evaluate_case(case: dict[str, Any]) -> dict[str, Any]:
    """Evaluate one candidate option against an exact declared scenario.

    Known hard failures produce UNAVAILABLE; unresolved evidence produces UNKNOWN;
    malformed or cross-scope records produce INVALID_INPUT. UNKNOWN never passes.
    """
    case_id = str(case.get("case_id", "MISSING_CASE_ID"))
    invalid: list[str] = []
    unknown: list[str] = []
    unavailable: list[str] = []
    scenario = _mapping(case.get("scenario"), "scenario")
    candidate = _mapping(case.get("candidate"), "candidate")
    required = _mapping(scenario.get("interval"), "scenario_interval")
    as_of = _integer(_required(scenario, "as_of"), "as_of")
    req_start = _integer(_required(required, "start"), "required_interval_start")
    req_end = _integer(_required(required, "end"), "required_interval_end")
    if req_end <= req_start or not (req_start <= as_of < req_end):
        invalid.append("INVALID_SCENARIO_TIME_WINDOW")

    # All evidence records must bind to the same service/cohort/scenario.
    for key in ("recovery_qualification", "dependency_assessment", "capacity", "access", "authority", "resource_allocation"):
        record = _mapping(candidate.get(key), key)
        if not _scope_match(record, scenario, key):
            invalid.append(f"{key.upper()}_SCOPE_MISMATCH")

    if invalid:
        return _result(case_id, INVALID, invalid, candidate)

    # Existing FSRE seven-predicate qualification is consumed, not reimplemented.
    recovery = candidate["recovery_qualification"]
    if not _has_ref(recovery, "qualification_ref"):
        invalid.append("RECOVERY_QUALIFICATION_REFERENCE_MISSING")
    recovery_status = _required(recovery, "disposition", "recovery_disposition")
    if recovery_status == "NOT_QUALIFIED":
        unavailable.append("RECOVERY_OPTION_NOT_QUALIFIED")
    elif recovery_status != "QUALIFIED":
        unknown.append("RECOVERY_QUALIFICATION_UNKNOWN")
    if not _interval_contains(recovery, required, "recovery_qualification"):
        unknown.append("RECOVERY_QUALIFICATION_NOT_VALID_FOR_FULL_INTERVAL")

    # Dependency status is supplied by Mycelix's time-qualified hypergraph owner.
    dep = candidate["dependency_assessment"]
    if _required(dep, "dependency_domain") != _required(scenario, "failure_domain_type"):
        invalid.append("DEPENDENCY_DOMAIN_MISMATCH")
    if _required(dep, "failure_domain_id") != _required(scenario, "failure_domain_id"):
        invalid.append("FAILURE_DOMAIN_ID_MISMATCH")
    if not _has_ref(dep, "query_ref"):
        invalid.append("DEPENDENCY_QUERY_REFERENCE_MISSING")
    digest = _required(dep, "snapshot_digest", "dependency_snapshot_digest")
    if not isinstance(digest, str) or not _DIGEST.fullmatch(digest):
        invalid.append("INVALID_DEPENDENCY_SNAPSHOT_DIGEST")
    dep_status = _required(dep, "disposition", "dependency_disposition")
    if not all(dep.get(k) is True for k in ("inventory_complete", "frontier_complete", "source_set_complete")):
        unknown.append("DEPENDENCY_INVENTORY_OR_FRONTIER_INCOMPLETE")
    if not _interval_contains(dep, required, "dependency_assessment"):
        unknown.append("DEPENDENCY_ASSESSMENT_NOT_VALID_FOR_FULL_INTERVAL")
    if dep_status == "SHARED_DEPENDENCY":
        unavailable.append("SHARES_DECLARED_FAILURE_DOMAIN")
    elif dep_status == "UNKNOWN_DEPENDENCY":
        unknown.append("DEPENDENCY_LINEAGE_UNKNOWN")
    elif dep_status != "NO_DECLARED_COMMON_DOMAIN":
        invalid.append("UNSUPPORTED_DEPENDENCY_DISPOSITION")

    # Capacity is owner-qualified and must be uncommitted for the whole interval.
    capacity = candidate["capacity"]
    cap_status = _required(capacity, "status", "capacity_status")
    if cap_status == "UNAVAILABLE":
        unavailable.append("CAPACITY_UNAVAILABLE")
    elif cap_status != "CONFIRMED":
        unknown.append("CAPACITY_NOT_CONFIRMED")
    if not _interval_contains(capacity, required, "capacity"):
        unknown.append("CAPACITY_NOT_VALID_FOR_FULL_INTERVAL")
    quantity = _integer(_required(capacity, "quantity"), "capacity_quantity")
    reserved = _integer(_required(capacity, "reserved_quantity"), "reserved_quantity")
    demand = _integer(_required(scenario, "required_capacity"), "required_capacity")
    if quantity < 0 or reserved < 0 or demand < 0 or reserved > quantity:
        invalid.append("INVALID_CAPACITY_ARITHMETIC")
    else:
        if _required(capacity, "unit") != _required(scenario, "capacity_unit"):
            invalid.append("CAPACITY_UNIT_MISMATCH")
        if quantity - reserved < demand:
            unavailable.append("INSUFFICIENT_UNCOMMITTED_CAPACITY")
    if not _has_ref(capacity, "evidence_ref"):
        invalid.append("CAPACITY_EVIDENCE_REFERENCE_MISSING")

    # Reachability is a separate owner-native predicate, not inferred from proximity.
    access = candidate["access"]
    if not _has_ref(access, "evidence_ref"):
        invalid.append("ACCESS_EVIDENCE_REFERENCE_MISSING")
    access_status = _required(access, "status", "access_status")
    if access_status == "INACCESSIBLE":
        unavailable.append("ACCESS_UNAVAILABLE")
    elif access_status != "REACHABLE":
        unknown.append("ACCESS_STATUS_UNKNOWN")
    if not _interval_contains(access, required, "access"):
        unknown.append("ACCESS_NOT_VALID_FOR_FULL_INTERVAL")

    # Authority must be current, purpose-bound and scope-bound for the full interval.
    authority = candidate["authority"]
    auth_status = _required(authority, "status", "authority_status")
    if auth_status in ("REVOKED", "EXPIRED", "DENIED"):
        unavailable.append("AUTHORITY_NOT_ACTIVE")
    elif auth_status != "ACTIVE":
        unknown.append("AUTHORITY_STATUS_UNKNOWN")
    if _required(authority, "purpose") != "service_delivery":
        invalid.append("AUTHORITY_PURPOSE_MISMATCH")
    if not _interval_contains(authority, required, "authority"):
        unavailable.append("AUTHORITY_NOT_VALID_FOR_FULL_INTERVAL")
    if not _has_ref(authority, "authority_ref"):
        invalid.append("AUTHORITY_REFERENCE_MISSING")

    allocation = candidate["resource_allocation"]
    allocation_status = _required(allocation, "status", "resource_allocation_status")
    if allocation_status == "DOUBLE_ALLOCATED":
        unavailable.append("RESOURCE_DOUBLE_ALLOCATION")
    elif allocation_status == "INFEASIBLE":
        unavailable.append("RESOURCE_ALLOCATION_INFEASIBLE")
    elif allocation_status != "FEASIBLE":
        unknown.append("RESOURCE_ALLOCATION_UNKNOWN")
    if not _interval_contains(allocation, required, "resource_allocation"):
        unknown.append("RESOURCE_ALLOCATION_NOT_VALID_FOR_FULL_INTERVAL")
    if not _has_ref(allocation, "reservation_ref"):
        invalid.append("RESOURCE_RESERVATION_REFERENCE_MISSING")

    handoff = _mapping(candidate.get("handoff"), "handoff")
    if not _scope_match(handoff, scenario, "handoff"):
        invalid.append("HANDOFF_SCOPE_MISMATCH")
    if not _has_ref(handoff, "handoff_ref"):
        invalid.append("HANDOFF_REFERENCE_MISSING")
    handoff_state = _required(handoff, "state", "handoff_state")
    previous_owner = _required(handoff, "current_owner")
    intended_recipient = _required(handoff, "intended_recipient")
    owner_after = previous_owner
    if not previous_owner or not intended_recipient or previous_owner == intended_recipient:
        invalid.append("INVALID_HANDOFF_PARTIES")
    transfer_accepted = False
    if handoff_state == "REJECTED":
        unavailable.append("RECIPIENT_DECLINED_TRANSFER")
    elif handoff_state == "ACCEPTED":
        accepted_by = _required(handoff, "accepted_by")
        accepted_at = _integer(_required(handoff, "accepted_at"), "handoff_accepted_at")
        if accepted_by != intended_recipient:
            invalid.append("TRANSFER_ACCEPTED_BY_WRONG_RECIPIENT")
        elif accepted_at > as_of or accepted_at < req_start:
            invalid.append("TRANSFER_ACCEPTANCE_OUTSIDE_AS_OF_WINDOW")
        else:
            before = _required(handoff, "residual_components_before")
            after = _required(handoff, "residual_components_after")
            if (
                not isinstance(before, list)
                or not isinstance(after, list)
                or any(not isinstance(item, str) or not item.strip() for item in before + after)
            ):
                invalid.append("INVALID_RESIDUAL_COMPONENT_LIST")
            elif not set(before).issubset(set(after)):
                invalid.append("RESIDUAL_OBLIGATION_LOST_ON_TRANSFER")
            else:
                transfer_accepted = True
                owner_after = intended_recipient
    elif handoff_state in ("NOT_REQUESTED", "PENDING"):
        # A request/pending message is not a handoff. Current owner remains responsible.
        if handoff.get("accepted_by") is not None or handoff.get("accepted_at") is not None:
            invalid.append("PENDING_HANDOFF_HAS_ACCEPTANCE_FIELDS")
    else:
        invalid.append("UNSUPPORTED_HANDOFF_STATE")

    if invalid:
        # Invalid scope/lineage prevents this composition from projecting an owner transition.
        return _result(case_id, INVALID, invalid, candidate, previous_owner, False)
    if unavailable:
        return _result(case_id, UNAVAILABLE, unavailable + unknown, candidate, owner_after, transfer_accepted)
    if unknown:
        # Acceptance is a distinct owner-native fact; it does not make the service option credible.
        return _result(case_id, UNKNOWN, unknown, candidate, owner_after, transfer_accepted)
    if transfer_accepted:
        return _result(case_id, QUALIFIED_ACCEPTED, ["NO_DECLARED_COMMON_DOMAIN_IN_COMPLETE_SCOPED_INVENTORY", "OWNER_TRANSFER_ACCEPTED_RESIDUALS_PRESERVED"], candidate, owner_after, True)
    reason = "HANDOFF_NOT_REQUESTED" if handoff_state == "NOT_REQUESTED" else "RECIPIENT_ACCEPTANCE_PENDING"
    return _result(case_id, QUALIFIED_STANDBY, ["NO_DECLARED_COMMON_DOMAIN_IN_COMPLETE_SCOPED_INVENTORY", "QUALIFIED_WITHIN_DECLARED_SCOPE", reason], candidate, owner_after, False)


def evaluate_case(case: dict[str, Any]) -> dict[str, Any]:
    try:
        return _evaluate_case(case)
    except ContractError as exc:
        candidate = case.get("candidate", {}) if isinstance(case, dict) else {}
        return _result(str(case.get("case_id", "MISSING_CASE_ID")), INVALID, [str(exc)], candidate)


def _result(case_id: str, disposition: str, reasons: list[str], candidate: dict[str, Any], owner_after: str | None = None, accepted: bool = False) -> dict[str, Any]:
    handoff = candidate.get("handoff", {}) if isinstance(candidate, dict) else {}
    owner_before = handoff.get("current_owner") if isinstance(handoff, dict) else None
    return {
        "case_id": case_id,
        "disposition": disposition,
        "reason_codes": sorted(set(reasons)),
        "current_owner_before": owner_before,
        "current_owner_after": owner_after if owner_after is not None else owner_before,
        "transfer_accepted": accepted,
        "service_delivery_established": False,
        "underlying_need_resolved": False,
        "claim_ceiling": CLAIM_CEILING,
    }


def validate_fixture(payload: dict[str, Any]) -> list[dict[str, Any]]:
    if payload.get("profile_version") != "0.1":
        raise ContractError("UNSUPPORTED_PROFILE_VERSION")
    cases = payload.get("cases")
    if not isinstance(cases, list) or not cases:
        raise ContractError("CASES_MUST_BE_NONEMPTY_ARRAY")
    ids = [c.get("case_id") for c in cases if isinstance(c, dict)]
    if len(ids) != len(cases) or len(ids) != len(set(ids)):
        raise ContractError("CASE_IDS_MISSING_OR_DUPLICATED")
    reports = []
    for case in cases:
        report = evaluate_case(case)
        expected = _mapping(case.get("expected"), "expected")
        if report["disposition"] != _required(expected, "disposition"):
            raise ContractError(f"{report['case_id']}:EXPECTED_DISPOSITION_MISMATCH:{expected.get('disposition')}!={report['disposition']}")
        expected_reasons = sorted(set(_required(expected, "reason_codes")))
        if report["reason_codes"] != expected_reasons:
            raise ContractError(f"{report['case_id']}:EXPECTED_REASON_MISMATCH:{expected_reasons}!={report['reason_codes']}")
        reports.append(report)
    return reports


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    try:
        payload = json.loads(args.fixture.read_text(encoding="utf-8"))
        result = {"profile_version": "0.1", "reports": validate_fixture(payload)}
    except (OSError, json.JSONDecodeError, ContractError) as exc:
        print(f"VALIDATION_ERROR: {exc}", file=sys.stderr)
        return 2
    text = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
