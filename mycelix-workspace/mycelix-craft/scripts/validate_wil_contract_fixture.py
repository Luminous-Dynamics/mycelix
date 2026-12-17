#!/usr/bin/env python3
"""Validate the Craft WIL JSON Schema and frozen fixture semantics.

This checks interchange syntax and selected invariants only. It does not verify
cryptographic signatures, organization authority, Holochain DHT state, or field
truth. Those belong to separately qualified owner systems.
"""

from __future__ import annotations

import json
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker

ROOT = Path(__file__).resolve().parents[1]
SCHEMA_PATH = ROOT / "contracts" / "craft_wil_offer_contract_v1.schema.json"
FIXTURE_PATH = ROOT / "contracts" / "craft_wil_offer_contract_v1.json"


def fail(message: str) -> None:
    print(f"FAIL: {message}", file=sys.stderr)
    raise SystemExit(1)


def load_json(path: Path) -> Any:
    try:
        with path.open("r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, json.JSONDecodeError) as error:
        fail(f"could not load {path}: {error}")


def validate_schema(schema: dict[str, Any], fixture: dict[str, Any]) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(
        validator.iter_errors(fixture),
        key=lambda error: (list(error.absolute_path), error.message),
    )
    if errors:
        for error in errors:
            location = "$" + "".join(
                f"[{part}]" if isinstance(part, int) else f".{part}"
                for part in error.absolute_path
            )
            print(f"{location}: {error.message}", file=sys.stderr)
        fail(f"{len(errors)} JSON Schema validation error(s)")


def semantic_checks(fixture: dict[str, Any]) -> None:
    cases = fixture["cases"]
    case_ids = [case["case_id"] for case in cases]
    duplicates = [case_id for case_id, count in Counter(case_ids).items() if count > 1]
    if duplicates:
        fail(f"duplicate case IDs: {duplicates}")

    for case in cases:
        case_id = case["case_id"]
        offer = case["offer"]
        commitments = case["commitments"]
        expected = case["expected"]
        disposition = expected["disposition"]

        if case["source_kind"] == "generic_job_posting":
            if offer is not None or commitments:
                fail(f"{case_id}: generic job posting must not masquerade as a WIL offer")
            continue

        if offer is None:
            fail(f"{case_id}: WIL offer case has no offer object")

        if offer["state"] == "committed":
            fail(f"{case_id}: offer status must not encode commitment state")
        if "learner_ref" in offer or "apprentice" in offer:
            fail(f"{case_id}: multi-slot offer contains a learner identity")
        if offer["issuer"]["organization_id"] != offer["organization_id"]:
            fail(f"{case_id}: issuer organization differs from offer organization")

        duplicate_commitments: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for commitment in commitments:
            if "learner_ref" in commitment or "apprentice" in commitment:
                fail(f"{case_id}: capacity commitment contains learner identity")
            duplicate_commitments[commitment["commitment_id"]].append(commitment)

            if (
                commitment["offer_id"] == offer["offer_id"]
                and commitment["offer_revision"] == offer["revision"]
                and commitment["issuer_id"] != offer["issuer"]["issuer_id"]
            ):
                fail(f"{case_id}: matching commitment issuer is not the offer issuer")

        conflicting_ids = [
            commitment_id
            for commitment_id, records in duplicate_commitments.items()
            if any(record != records[0] for record in records[1:])
        ]
        if conflicting_ids and disposition != "indeterminate":
            fail(
                f"{case_id}: conflicting commitment-ID reuse must remain indeterminate"
            )

        if offer["support"]["required"] and (
            offer["support"]["funding_status"] != "confirmed"
            or offer["support"]["payment_status"] != "paid"
        ):
            if disposition != "hold_support":
                fail(f"{case_id}: required support/payment hold was not preserved")

        if any(
            resource["allocation_status"] != "allocated"
            for resource in offer["capacity"]["shared_resources"]
        ):
            if disposition != "requires_portfolio_allocation":
                fail(f"{case_id}: unresolved shared resource was counted as supply")

        if any(evidence["status"] in {"unknown", "stale", "conflicting"} for evidence in offer["evidence"]):
            if disposition != "indeterminate":
                fail(f"{case_id}: uncertain source evidence was promoted to a result")

        matching_active = [
            commitment
            for commitment in commitments
            if commitment["offer_id"] == offer["offer_id"]
            and commitment["offer_revision"] == offer["revision"]
            and commitment["authority_status"] == "confirmed"
            and commitment["state"] == "active"
            and commitment["period"]["start_date"] <= case["as_of"]
            and commitment["period"]["end_date"] >= case["as_of"]
        ]

        if case_id == "CW-17" and (
            offer["support"]["payment_status"] != "paid"
            or disposition != "hold_support"
        ):
            fail("CW-17: pending required payment must block the offer")
        if case_id == "CW-18" and matching_active:
            fail("CW-18: stale offer revision must not authorize capacity")
        if case_id == "CW-19":
            replay = duplicate_commitments.get("commit-CW-19-0", [])
            if len(replay) != 2 or replay[0] != replay[1]:
                fail("CW-19: idempotent replay must duplicate identical commitment bytes")
            if expected["committed_slots"] != 6:
                fail("CW-19: identical commitment replay inflated capacity")
        if case_id == "CW-20":
            if not conflicting_ids or disposition != "indeterminate":
                fail("CW-20: conflicting commitment-ID reuse must remain indeterminate")
        if disposition == "qualified_uncommitted" and matching_active:
            fail(f"{case_id}: qualified-uncommitted case has a matching active commitment")
        if expected["committed_slots"] not in (None, 0) and not matching_active:
            fail(f"{case_id}: nonzero committed capacity has no matching active commitment")

        if case["agreement"] is not None:
            agreement = case["agreement"]
            if agreement["offer_id"] != offer["offer_id"]:
                fail(f"{case_id}: agreement points to a different offer")
            if agreement["offer_revision"] != offer["revision"]:
                fail(f"{case_id}: agreement points to a different offer revision")
            if agreement["employer_id"] != offer["organization_id"]:
                fail(f"{case_id}: agreement employer differs from offer organization")
            if agreement["consent"] != "all_parties_confirmed":
                fail(f"{case_id}: synthetic started agreement lacks explicit consent")

    duplicate_lineages: dict[str, list[str]] = defaultdict(list)
    for case in cases:
        if case["offer"] is not None:
            duplicate_lineages[case["offer"]["lineage_id"]].append(case["case_id"])
        for offer in case["related_offers"]:
            duplicate_lineages[offer["lineage_id"]].append(case["case_id"])

    for case in cases:
        if case["case_id"] == "CW-07":
            primary = case["offer"]["lineage_id"]
            if not any(offer["lineage_id"] == primary for offer in case["related_offers"]):
                fail("CW-07: duplicate-lineage control does not actually share lineage")
            if case["expected"]["disposition"] != "deduplicated":
                fail("CW-07: duplicate-lineage control must expect deduplication")


def main() -> None:
    schema = load_json(SCHEMA_PATH)
    fixture = load_json(FIXTURE_PATH)
    validate_schema(schema, fixture)
    semantic_checks(fixture)
    print(
        "PASS: Draft 2020-12 schema + "
        f"{len(fixture['cases'])} synthetic WIL cases + semantic controls"
    )


if __name__ == "__main__":
    main()
