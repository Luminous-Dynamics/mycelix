#!/usr/bin/env python3
"""Validate Mycelix organization-authority schema and frozen fixture."""

from __future__ import annotations

import json
import sys
from collections import Counter
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker

ROOT = Path(__file__).resolve().parents[1]
SCHEMA_PATH = ROOT / "contracts" / "organization_authority_grants_v1.schema.json"
FIXTURE_PATH = ROOT / "contracts" / "organization_authority_grants_v1.json"


def fail(message: str) -> None:
    print(f"FAIL: {message}", file=sys.stderr)
    raise SystemExit(1)


def load_json(path: Path) -> Any:
    try:
        with path.open("r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, json.JSONDecodeError) as error:
        fail(f"could not load {path}: {error}")


def validate_scope(scope: dict[str, Any], label: str) -> None:
    values = (
        "programme_ids",
        "task_scope_ids",
        "qualification_route_ids",
        "site_ids",
        "regions",
    )
    if scope["scope_mode"] == "enumerated":
        if any(not scope[key] for key in values):
            fail(f"{label}: enumerated scope must explicitly bound every dimension")
    elif any(scope[key] for key in values):
        fail(f"{label}: all-in-organization scope must not carry enumerated values")


def main() -> None:
    schema = load_json(SCHEMA_PATH)
    fixture = load_json(FIXTURE_PATH)
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(
        validator.iter_errors(fixture),
        key=lambda error: (list(error.absolute_path), error.message),
    )
    if errors:
        for error in errors:
            print(f"{list(error.absolute_path)}: {error.message}", file=sys.stderr)
        fail(f"{len(errors)} schema validation error(s)")

    cases = fixture["cases"]
    ids = [case["case_id"] for case in cases]
    duplicates = [key for key, count in Counter(ids).items() if count > 1]
    if duplicates:
        fail(f"duplicate case IDs: {duplicates}")

    by_id = {case["case_id"]: case for case in cases}
    for case in cases:
        if case["delegation"] is not None:
            if case["case_id"] != "OA-20" and case["delegation"]["delegator_key_id"] != case["grant"]["actor_key_id"]:
                fail(f"{case['case_id']}: delegation key must match the parent grant actor key")
            if case["case_id"] != "OA-28" and case["delegation"]["signature_signer_key_id"] != case["delegation"]["delegator_key_id"]:
                fail(f"{case['case_id']}: delegation signature signer must match the delegator key")
        proof = case["grant"]["issuer_control_proof"]
        if case["case_id"] != "OA-30":
            if proof["authority_epoch"] != case["organization"]["authority_epoch"]:
                fail(f"{case['case_id']}: issuer proof epoch must match current organization epoch")
            for duplicate in case["duplicate_grants"]:
                if duplicate["issuer_control_proof"]["authority_epoch"] != case["organization"]["authority_epoch"]:
                    fail(f"{case['case_id']}: duplicate grant proof epoch must match current organization epoch")
        if case["case_id"] != "OA-27":
            if case["grant"]["signature_signer_key_id"] != proof["issuer_key_id"]:
                fail(f"{case['case_id']}: grant signature signer must match authorized issuer key")
        if case["case_id"] not in ("OA-22", "OA-23"):
            if proof["issuer_key_id"] != case["organization"]["control_key_id"]:
                fail(f"{case['case_id']}: issuer key must match organization control key")
            if proof["control_policy_id"] != case["organization"]["control_policy_id"]:
                fail(f"{case['case_id']}: issuer policy ID must match organization policy")
            if proof["control_policy_revision"] != case["organization"]["control_policy_revision"]:
                fail(f"{case['case_id']}: issuer policy revision must match organization revision")
        if case["replay"]["idempotency_key"] != case["request"]["idempotency_key"]:
            fail(f"{case['case_id']}: replay envelope idempotency key must match request")
        if case["replay"]["payload_digest"] != case["request"]["payload_digest"]:
            fail(f"{case['case_id']}: replay envelope digest must match request")
        for receipt in case["replay"]["prior_receipts"]:
            if case["case_id"] not in ("OA-25", "OA-26", "OA-29"):
                if receipt["actor_key_id"] != case["request"]["actor_key_id"]:
                    fail(f"{case['case_id']}: prior receipt actor key must match request")
                if receipt["scope"] != case["request"]["scope"]:
                    fail(f"{case['case_id']}: prior receipt scope must match request")
        org = case["organization"]
        if org["control_key_status"] == "unknown" and org["control_status"] == "confirmed":
            fail(f"{case['case_id']}: confirmed control cannot rely on unknown controller key status")
        validate_scope(case["grant"]["scope"], f"{case['case_id']}/grant")
        if case["delegation"] is not None:
            validate_scope(case["delegation"]["scope"], f"{case['case_id']}/delegation")

    broad = by_id["OA-09"]
    parent = broad["grant"]
    child = broad["delegation"]
    if set(child["actions"]).issubset(parent["actions"]):
        fail("OA-09 must broaden its parent action set")
    if set(child["scope"]["site_ids"]).issubset(parent["scope"]["site_ids"]):
        fail("OA-09 must broaden its parent site scope")
    if child["valid_until"] <= parent["valid_until"]:
        fail("OA-09 must outlive its parent grant")
    if broad["expected"]["disposition"] != "invalid_delegation":
        fail("OA-09 widening must be rejected")

    narrow = by_id["OA-17"]
    parent = narrow["grant"]
    child = narrow["delegation"]
    if not set(child["actions"]).issubset(parent["actions"]):
        fail("OA-17 delegated actions must be a subset of the parent")
    if child["valid_from"] < parent["valid_from"] or child["valid_until"] > parent["valid_until"]:
        fail("OA-17 delegation interval must be inside the parent")
    if narrow["delegated_membership"]["actor_did"] != narrow["request"]["actor_did"]:
        fail("OA-17 membership must bind the acting delegatee")
    if narrow["delegated_membership"]["organization_id"] != narrow["request"]["organization_id"]:
        fail("OA-17 delegate must be a member of the same organization")
    if narrow["expected"]["disposition"] != "authorized":
        fail("OA-17 narrower delegation must be authorized")
    if narrow["organization"]["control_key_status"] != "active":
        fail("OA-17 must use an active organization control key")

    if by_id["OA-18"]["delegated_membership"]["actor_key_status"] != "revoked":
        fail("OA-18 must exercise revoked delegatee key state")
    if by_id["OA-19"]["delegated_membership"]["actor_key_status"] != "unknown":
        fail("OA-19 must exercise unknown delegatee key state")
    if by_id["OA-20"]["delegation"]["delegator_key_id"] == by_id["OA-20"]["grant"]["actor_key_id"]:
        fail("OA-20 must use a delegation signer key outside the parent grant")
    if by_id["OA-21"]["membership"]["actor_key_status"] != "unknown":
        fail("OA-21 must exercise unknown direct member key state")

    same = by_id["OA-10"]
    receipt = same["replay"]["prior_receipts"][0]
    if receipt["payload_digest"] != same["request"]["payload_digest"]:
        fail("OA-10 must use identical payload digest")
    if receipt["idempotency_key"] != same["request"]["idempotency_key"]:
        fail("OA-10 must use the same idempotency key")

    changed = by_id["OA-11"]
    if changed["replay"]["prior_receipts"][0]["payload_digest"] == changed["request"]["payload_digest"]:
        fail("OA-11 must change the payload digest")
    sequence = by_id["OA-12"]
    if sequence["request"]["sequence"] > sequence["replay"]["last_accepted_sequence"]:
        fail("OA-12 must use a non-monotonic sequence")

    conflict = by_id["OA-16"]
    grants = [conflict["grant"], *conflict["duplicate_grants"]]
    if len({grant["grant_id"] for grant in grants}) != 1:
        fail("OA-16 must reuse one grant ID")
    if all(grant == grants[0] for grant in grants[1:]):
        fail("OA-16 must contain conflicting grant contents")
    if conflict["expected"]["disposition"] != "indeterminate":
        fail("OA-16 conflicting grant ID must remain indeterminate")

    if by_id["OA-22"]["grant"]["issuer_control_proof"]["issuer_key_id"] == by_id["OA-22"]["organization"]["control_key_id"]:
        fail("OA-22 must use a mismatched organization issuer key")
    if by_id["OA-23"]["grant"]["issuer_control_proof"]["control_policy_revision"] == by_id["OA-23"]["organization"]["control_policy_revision"]:
        fail("OA-23 must use a stale organization policy revision")
    if by_id["OA-24"]["grant"]["issuer_key_status"] != "unknown":
        fail("OA-24 must exercise unknown issuer-key status")
    if by_id["OA-25"]["request"]["actor_key_id"] == by_id["OA-25"]["replay"]["prior_receipts"][0]["actor_key_id"]:
        fail("OA-25 must change the request actor key without changing the prior receipt")
    if by_id["OA-26"]["request"]["scope"] == by_id["OA-26"]["replay"]["prior_receipts"][0]["scope"]:
        fail("OA-26 must change the request scope without changing the prior receipt")
    if by_id["OA-27"]["grant"]["signature_signer_key_id"] == by_id["OA-27"]["grant"]["issuer_control_proof"]["issuer_key_id"]:
        fail("OA-27 must use a grant signature signer outside the authorized issuer key")
    if by_id["OA-28"]["delegation"]["signature_signer_key_id"] == by_id["OA-28"]["delegation"]["delegator_key_id"]:
        fail("OA-28 must use a delegation signature signer outside the delegator key")
    if len(by_id["OA-29"]["replay"]["prior_receipts"]) != 2:
        fail("OA-29 must contain two prior receipts")
    if by_id["OA-29"]["replay"]["prior_receipts"][0]["idempotency_key"] != by_id["OA-29"]["replay"]["prior_receipts"][1]["idempotency_key"]:
        fail("OA-29 receipts must collide on the idempotency key")
    if by_id["OA-29"]["replay"]["prior_receipts"][0]["scope"] == by_id["OA-29"]["replay"]["prior_receipts"][1]["scope"]:
        fail("OA-29 receipts must differ in effective scope")
    if by_id["OA-30"]["organization"]["authority_epoch"] == by_id["OA-30"]["grant"]["issuer_control_proof"]["authority_epoch"]:
        fail("OA-30 must present a stale issuer-control authority epoch")
    if by_id["OA-30"]["expected"]["disposition"] != "denied":
        fail("OA-30 stale authority epoch must be denied")

    print(f"PASS: Draft 2020-12 schema + {len(cases)} synthetic authority cases")


if __name__ == "__main__":
    main()
