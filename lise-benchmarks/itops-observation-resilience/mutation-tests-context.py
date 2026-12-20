#!/usr/bin/env python3
"""Adversarial structural and semantic mutations for context-package fixtures."""
from __future__ import annotations

import copy
import sys

import validate_context

CASES = validate_context.load(validate_context.CASES)
EXPECTED = {item["case_id"]: item["disposition"] for item in validate_context.load(validate_context.EXPECTED)["expected"]}


def get_case(case_id: str):
    return copy.deepcopy(next(item for item in CASES["cases"] if item["case_id"] == case_id))


def main() -> int:
    mutations = []

    def add(name, case_id, mutate, expected):
        mutations.append((name, case_id, mutate, expected))

    add(
        "stale-label-cannot-override-age-window", "CXT-002",
        lambda c: c["items"][0].update(validity="CURRENT"),
        "STALE_NOT_CURRENT",
    )
    add(
        "post-frontier-observation-remains-unavailable", "CXT-010",
        lambda c: c["items"][0].update(validity="CURRENT"),
        "NOT_AVAILABLE_AT_FRONTIER",
    )
    add(
        "pre-frontier-knowledge-does-not-override-future-effective-time", "CXT-011",
        lambda c: c["items"][0].update(validity="CURRENT"),
        "NOT_EFFECTIVE_AT_FRONTIER",
    )
    add(
        "superseded-source-invalidates-derived-descendant", "CXT-005",
        lambda c: c["items"][1].update(correction_status="CURRENT"),
        "INVALIDATED_REPLAN_REQUIRED",
    )
    add(
        "shared-root-cannot-be-counted-twice", "CXT-003",
        lambda c: c["items"][1].update(source_relationship="QUALIFIED_INDEPENDENT"),
        "DEPENDENT_NOT_INDEPENDENT",
    )
    add(
        "provider-report-never-proves-external-effect", "CXT-008",
        lambda c: c.update(context_use="CONTEXT_ONLY"),
        "CONTEXT_ONLY_NOT_EFFECT_PROOF",
    )
    add(
        "unknown-rights-remain-quarantined", "CXT-006",
        lambda c: c["items"][0].update(owner_qualification="VERIFIED_FOR_DECLARED_CONTEXT"),
        "QUARANTINED_RIGHTS_UNKNOWN",
    )
    add(
        "scope-bound-item-still-blocked", "CXT-004",
        lambda c: c["items"][0].update(predicate="service.version"),
        "BLOCKED_SCOPE",
    )
    add(
        "unknown-lineage-not-promoted", "CXT-009",
        lambda c: c["items"][0].update(owner_qualification="VERIFIED_FOR_DECLARED_CONTEXT"),
        "INDETERMINATE_LINEAGE",
    )
    add(
        "conflict-cannot-be-auto-voted", "CXT-007",
        lambda c: c.update(resolution="OWNER_RESOLVED"),
        "INVALID_CONFLICT_RESOLUTION_RECEIPT_MISSING",
    )

    rejected = 0
    for name, case_id, mutate, expected in mutations:
        case = get_case(case_id)
        mutate(case)
        try:
            actual = validate_context.classify(case)
        except validate_context.ContextError:
            actual = "INVALID"
        if actual != expected:
            print(f"FAIL\t{name}\texpected={expected}\tactual={actual}")
            return 1
        print(f"REJECTED\t{name}\t{actual}")
        rejected += 1

    # Structural controls must fail closed.
    structural = []
    duplicate = get_case("CXT-001")
    duplicate["items"].append(copy.deepcopy(duplicate["items"][0]))
    structural.append(("duplicate-item-id", duplicate))
    dangling = get_case("CXT-001")
    dangling["edges"] = [{"edge_id":"dangling","from":"deploy-live","to":"missing","kind":"DERIVED_FROM"}]
    structural.append(("dangling-edge", dangling))
    cyclic = get_case("CXT-005")
    cyclic["edges"].append({"edge_id":"cycle","from":"derived-playbook","to":"old-runbook","kind":"DEPENDS_ON"})
    structural.append(("derived-dependency-cycle", cyclic))

    for name, case in structural:
        try:
            validate_context.classify(case)
        except validate_context.ContextError:
            print(f"REJECTED\t{name}\tINVALID")
            rejected += 1
        else:
            print(f"FAIL\t{name}\tunexpectedly accepted")
            return 1

    total = len(mutations) + len(structural)
    print(f"PASS: all {rejected}/{total} context-package mutations rejected or safely downgraded")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
