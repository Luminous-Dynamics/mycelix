#!/usr/bin/env python3
"""Independent Python oracle for organization-scoped authority fixtures.

This intentionally reimplements the policy decision from the JSON contract.
It does not import the Rust evaluator and does not use fixture.expected while
computing a decision. The expected field is read only after evaluation to
compare two independently represented results.

The script uses only the Python standard library so it can run before Cargo.
It is a differential oracle for the frozen synthetic corpus, not a production
signature verifier or an authorization service.
"""

from __future__ import annotations

from copy import deepcopy
import json
from pathlib import Path
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "contracts" / "organization_authority_grants_v1.json"

SCOPE_DIMENSIONS = (
    ("programme_ids", "programme_id"),
    ("task_scope_ids", "task_scope_id"),
    ("qualification_route_ids", "qualification_route_id"),
    ("site_ids", "site_id"),
    ("regions", "region"),
)


def in_interval(start: str, end: str, instant: str) -> bool:
    """The fixture uses normalized ISO-8601 calendar dates."""
    return start <= instant <= end


def expired(start: str, end: str, instant: str) -> bool:
    return not in_interval(start, end, instant)


def scope_is_well_formed(scope: dict[str, Any]) -> bool:
    mode = scope.get("scope_mode")
    if mode == "enumerated":
        return all(
            isinstance(scope.get(field), list) and bool(scope[field])
            for field, _ in SCOPE_DIMENSIONS
        )
    if mode == "all_in_organization":
        return all(
            isinstance(scope.get(field), list) and not scope[field]
            for field, _ in SCOPE_DIMENSIONS
        )
    return False


def scope_contains(scope: dict[str, Any], requested: dict[str, Any]) -> bool:
    if not scope_is_well_formed(scope):
        return False
    if scope["scope_mode"] == "all_in_organization":
        return True
    return all(
        requested.get(request_field) in scope[grant_field]
        for grant_field, request_field in SCOPE_DIMENSIONS
    )


def child_scope_is_bounded(
    child: dict[str, Any], parent: dict[str, Any]
) -> bool:
    if not scope_is_well_formed(child) or not scope_is_well_formed(parent):
        return False
    if parent["scope_mode"] == "all_in_organization":
        return True
    if child["scope_mode"] == "all_in_organization":
        return False
    return all(
        set(child[field]).issubset(set(parent[field]))
        for field, _ in SCOPE_DIMENSIONS
    )


def key_outcome(status: str) -> str | None:
    return {
        "revoked": "revoked",
        "expired": "expired",
        "unknown": "indeterminate",
    }.get(status)


def member_outcome(status: str) -> str | None:
    return {
        "revoked": "revoked",
        "suspended": "suspended",
        "unknown": "indeterminate",
    }.get(status)


def evidence_outcome(status: str) -> str | None:
    return {
        "revoked": "revoked",
        "unknown": "indeterminate",
        "stale": "indeterminate",
        "conflicting": "indeterminate",
    }.get(status)


def grant_proof_outcome(status: str) -> str | None:
    return {
        "revoked": "revoked",
        "expired": "expired",
        "invalid": "denied",
        "unknown": "indeterminate",
    }.get(status)


def decision(case: dict[str, Any]) -> str:
    """Compute one disposition without consulting the fixture's expected value."""
    request = case["request"]
    organization = case["organization"]
    membership = case["membership"]
    grant = case["grant"]
    replay = case["replay"]
    instant = case["as_of"]

    # A previously accepted operation is checked before current authority.
    matching_receipts = [
        item
        for item in replay["prior_receipts"]
        if item["idempotency_key"] == request["idempotency_key"]
    ]
    if len(matching_receipts) > 1:
        return "replay_conflict"
    prior = matching_receipts[0] if matching_receipts else None
    if prior is not None:
        same_operation = (
            prior["sequence"] <= replay["last_accepted_sequence"]
            and prior["payload_digest"] == request["payload_digest"]
            and prior["organization_id"] == request["organization_id"]
            and prior["actor_did"] == request["actor_did"]
            and prior["actor_key_id"] == request["actor_key_id"]
            and prior["action"] == request["action"]
            and prior["scope"] == request["scope"]
        )
        return "idempotent_replay" if same_operation else "replay_conflict"

    # Rust uses checked_add on u64; preserve its overflow behavior.
    last_sequence = replay["last_accepted_sequence"]
    if last_sequence >= (2**64 - 1) or last_sequence + 1 != request["sequence"]:
        return "sequence_conflict"
    if case["source_status"] != "available":
        return "indeterminate"

    # A duplicate ID with different grant contents is ambiguous.
    grant_records = [grant, *case["duplicate_grants"]]
    seen: dict[str, dict[str, Any]] = {}
    for candidate in grant_records:
        grant_id = candidate["grant_id"]
        if grant_id in seen and seen[grant_id] != candidate:
            return "indeterminate"
        seen[grant_id] = candidate

    control_status = organization["control_status"]
    if control_status == "revoked":
        return "revoked"
    if control_status in ("unknown", "unestablished"):
        return "indeterminate"

    proof_status = organization["control_proof_status"]
    proof_result = grant_proof_outcome(proof_status)
    if proof_result is not None:
        return proof_result

    key_result = key_outcome(organization["control_key_status"])
    if key_result is not None:
        return key_result
    if expired(
        organization["control_valid_from"],
        organization["control_valid_until"],
        instant,
    ):
        return "expired"
    if organization["organization_id"] != request["organization_id"]:
        return "denied"

    if (
        replay["idempotency_key"] != request["idempotency_key"]
        or replay["payload_digest"] != request["payload_digest"]
    ):
        return "replay_conflict"

    member_result = member_outcome(membership["status"])
    if member_result is not None:
        return member_result
    evidence_result = evidence_outcome(membership["evidence_status"])
    if evidence_result is not None:
        return evidence_result
    key_result = key_outcome(membership["actor_key_status"])
    if key_result is not None:
        return key_result
    if expired(membership["valid_from"], membership["valid_until"], instant):
        return "expired"
    if membership["organization_id"] != request["organization_id"]:
        return "denied"

    grant_status = grant["status"]
    if grant_status == "revoked":
        return "revoked"
    if grant_status == "suspended":
        return "suspended"
    if grant_status == "superseded":
        return "expired"
    if expired(grant["valid_from"], grant["valid_until"], instant):
        return "expired"

    key_result = key_outcome(grant["issuer_key_status"])
    if key_result is not None:
        return key_result

    signature_status = grant["signature_status"]
    if signature_status == "invalid":
        return "denied"
    if signature_status == "unknown":
        return "indeterminate"

    proof = grant["issuer_control_proof"]
    proof_result = grant_proof_outcome(proof["status"])
    if proof_result is not None:
        return proof_result

    grant_matches_current_authority = (
        grant["organization_id"] == request["organization_id"]
        and proof["organization_id"] == request["organization_id"]
        and proof["issuer_key_id"] == organization["control_key_id"]
        and grant["signature_signer_key_id"] == proof["issuer_key_id"]
        and proof["control_policy_id"] == organization["control_policy_id"]
        and proof["control_policy_revision"]
        == organization["control_policy_revision"]
        and proof["authority_epoch"] == organization["authority_epoch"]
        and grant["membership_id"] == membership["membership_id"]
        and grant["actor_did"] == membership["actor_did"]
        and grant["actor_key_id"] == membership["actor_key_id"]
        and grant["role_id"] == membership["role_id"]
    )
    if not grant_matches_current_authority:
        return "denied"
    if not scope_is_well_formed(grant["scope"]):
        return "denied"

    is_direct_actor = (
        request["actor_did"] == grant["actor_did"]
        and request["actor_key_id"] == grant["actor_key_id"]
    )
    if is_direct_actor:
        if request["action"] not in grant["actions"]:
            return "denied"
        return (
            "authorized"
            if scope_contains(grant["scope"], request["scope"])
            else "scope_mismatch"
        )

    delegation = case["delegation"]
    if delegation is None:
        return "denied"

    delegation_status = delegation["status"]
    if delegation_status == "revoked":
        return "revoked"
    if delegation_status == "suspended":
        return "suspended"
    if delegation_status == "unknown":
        return "indeterminate"

    delegation_signature = delegation["signature_status"]
    if delegation_signature == "invalid":
        return "invalid_delegation"
    if delegation_signature == "unknown":
        return "indeterminate"
    if delegation["signature_signer_key_id"] != delegation["delegator_key_id"]:
        return "invalid_delegation"

    delegate_membership = case["delegated_membership"]
    delegate_membership_id = (
        delegate_membership["membership_id"] if delegate_membership else ""
    )
    bounded_delegation = (
        delegation["parent_grant_id"] == grant["grant_id"]
        and delegation["organization_id"] == grant["organization_id"]
        and delegation["delegator_did"] == grant["actor_did"]
        and delegation["delegator_key_id"] == grant["actor_key_id"]
        and delegation["delegatee_did"] == request["actor_did"]
        and delegation["delegatee_membership_id"] == delegate_membership_id
        and delegation["valid_from"] >= grant["valid_from"]
        and delegation["valid_until"] <= grant["valid_until"]
        and not expired(
            delegation["valid_from"], delegation["valid_until"], instant
        )
        and all(action in grant["actions"] for action in delegation["actions"])
        and child_scope_is_bounded(delegation["scope"], grant["scope"])
    )
    if not bounded_delegation:
        return "invalid_delegation"
    if delegate_membership is None:
        return "invalid_delegation"

    member_result = member_outcome(delegate_membership["status"])
    if member_result is not None:
        return member_result
    evidence_result = evidence_outcome(delegate_membership["evidence_status"])
    if evidence_result is not None:
        return evidence_result
    key_result = key_outcome(delegate_membership["actor_key_status"])
    if key_result is not None:
        return key_result
    if expired(
        delegate_membership["valid_from"],
        delegate_membership["valid_until"],
        instant,
    ):
        return "expired"

    delegate_matches_request = (
        delegate_membership["organization_id"] == request["organization_id"]
        and delegate_membership["actor_did"] == request["actor_did"]
        and delegate_membership["actor_key_id"] == request["actor_key_id"]
        and delegate_membership["role_id"] == delegation["delegatee_role_id"]
        and delegate_membership["membership_id"] == delegation["delegatee_membership_id"]
    )
    if not delegate_matches_request:
        return "denied"
    if request["action"] not in delegation["actions"]:
        return "denied"
    if not scope_contains(delegation["scope"], request["scope"]):
        return "scope_mismatch"
    return "authorized"


def require(name: str, actual: str, expected: str) -> None:
    if actual != expected:
        raise AssertionError(f"{name}: expected {expected}, got {actual}")


def run_oracle(cases: list[dict[str, Any]]) -> int:
    if len(cases) != 30:
        raise AssertionError(f"expected 30 frozen cases, got {len(cases)}")
    seen: set[str] = set()
    for item in cases:
        case_id = item["case_id"]
        if case_id in seen:
            raise AssertionError(f"duplicate case ID: {case_id}")
        seen.add(case_id)
        actual = decision(item)
        expected = item["expected"]["disposition"]
        require(case_id, actual, expected)

    by_id = {item["case_id"]: item for item in cases}

    # Metamorphic checks: change one authoritative input and require the
    # independently computed result to change for the intended reason.
    mutated = deepcopy(by_id["OA-01"])
    mutated["membership"]["actor_key_status"] = "unknown"
    require("member key unknown", decision(mutated), "indeterminate")

    mutated = deepcopy(by_id["OA-01"])
    mutated["grant"]["issuer_control_proof"]["issuer_key_id"] = "did:key:wrong"
    require("issuer key mismatch", decision(mutated), "denied")

    mutated = deepcopy(by_id["OA-01"])
    mutated["grant"]["issuer_control_proof"]["control_policy_revision"] = "r0"
    require("issuer policy drift", decision(mutated), "denied")

    mutated = deepcopy(by_id["OA-01"])
    mutated["grant"]["signature_signer_key_id"] = "did:key:unbound"
    require("grant signature signer mismatch", decision(mutated), "denied")

    mutated = deepcopy(by_id["OA-01"])
    mutated["organization"]["authority_epoch"] += 1
    require("organization authority epoch drift", decision(mutated), "denied")

    mutated = deepcopy(by_id["OA-17"])
    mutated["delegation"]["delegator_key_id"] = "did:key:wrong"
    require("delegator key mismatch", decision(mutated), "invalid_delegation")

    mutated = deepcopy(by_id["OA-17"])
    mutated["delegation"]["scope"]["regions"].append("Eastern Cape")
    require("delegation scope widening", decision(mutated), "invalid_delegation")

    mutated = deepcopy(by_id["OA-17"])
    mutated["delegation"]["signature_signer_key_id"] = "did:key:unbound"
    require("delegation signature signer mismatch", decision(mutated), "invalid_delegation")

    mutated = deepcopy(by_id["OA-10"])
    mutated["replay"]["prior_receipts"][0]["scope"]["site_id"] = "other-site"
    require("replay scope mismatch", decision(mutated), "replay_conflict")

    mutated = deepcopy(by_id["OA-10"])
    mutated["replay"]["prior_receipts"][0]["actor_key_id"] = "did:key:rotated"
    require("replay key mismatch", decision(mutated), "replay_conflict")

    mutated = deepcopy(by_id["OA-10"])
    conflicting_receipt = deepcopy(mutated["replay"]["prior_receipts"][0])
    conflicting_receipt["scope"]["site_id"] = "site-conflicting-receipt"
    mutated["replay"]["prior_receipts"].append(conflicting_receipt)
    require("duplicate idempotency receipt", decision(mutated), "replay_conflict")

    # The corpus includes a legitimate positive control; an all-deny
    # implementation cannot qualify by rejecting every operation.
    require("legitimate positive control", decision(by_id["OA-01"]), "authorized")

    print(
        "PASS: independent Python authority oracle "
        f"{len(cases)}/{len(cases)} frozen dispositions"
    )
    print("PASS: 12 authority/replay metamorphic controls")
    print("PASS: legitimate positive control prevents all-deny qualification")
    return 0


def main() -> int:
    try:
        with FIXTURE.open("r", encoding="utf-8") as handle:
            fixture = json.load(handle)
        if fixture.get("schema_version") != "1.0.0":
            raise AssertionError("unsupported authority fixture schema_version")
        if fixture.get("evidence_class") != "SYNTHETIC_TEST_ONLY":
            raise AssertionError("authority oracle fixture must remain SYNTHETIC_TEST_ONLY")
        return run_oracle(fixture["cases"])
    except (OSError, json.JSONDecodeError, KeyError, TypeError, AssertionError) as error:
        print(f"FAIL: independent authority oracle: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
