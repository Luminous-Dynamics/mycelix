#!/usr/bin/env python3
"""Verify exact upstream PR refs, Git blobs, schemas and semantic case anchors."""
from __future__ import annotations

import hashlib
import json
import pathlib
import subprocess
import sys
import urllib.error
import urllib.request
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker

from validate import DEFAULT_DEPENDENCIES, load, validate_dependencies

ROOT = pathlib.Path(__file__).resolve().parent
REPOSITORY = "Luminous-Dynamics/mycelix"
RAW_BASE = "https://raw.githubusercontent.com"

EXPECTED_PR_REFS = {
    "recovery_planner": 6890,
    "decision_sufficiency": 6892,
    "attempt_history": 6883,
}


def fail(message: str) -> None:
    raise ValueError(message)


def git(*args: str) -> bytes:
    result = subprocess.run(
        ["git", *args],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if result.returncode != 0:
        fail(
            "git " + " ".join(args) + " failed: "
            + result.stderr.decode("utf-8", errors="replace").strip()
        )
    return result.stdout


def current_pr_head(pr_number: int) -> str:
    ref = f"refs/pull/{pr_number}/head"
    output = git("ls-remote", "origin", ref).decode("utf-8").strip().splitlines()
    matches = [line.split()[0] for line in output if line.endswith(ref)]
    if len(matches) != 1:
        fail(f"PR #{pr_number}: expected one public head ref, found {len(matches)}")
    return matches[0]


def fetch_pinned_blob(commit: str, path: str) -> bytes:
    url = f"{RAW_BASE}/{REPOSITORY}/{commit}/{path}"
    request = urllib.request.Request(
        url,
        headers={
            "Accept": "application/octet-stream",
            "User-Agent": "Luminous-Dynamics-ITOPS-observation-resilience-validator",
        },
    )
    try:
        with urllib.request.urlopen(request, timeout=30) as response:
            return response.read()
    except (urllib.error.URLError, TimeoutError) as exc:
        fail(f"could not retrieve pinned upstream artifact {path} at {commit}: {exc}")


def git_blob_sha(content: bytes) -> str:
    header = f"blob {len(content)}\0".encode("ascii")
    return hashlib.sha1(header + content).hexdigest()


def verify_pinned_objects(manifest: dict[str, Any]) -> dict[str, dict[str, Any]]:
    validate_dependencies(manifest)
    upstream = {item["id"]: item for item in manifest["upstream"]}
    if set(upstream) != set(EXPECTED_PR_REFS):
        fail("upstream dependency identity set changed")

    documents: dict[str, dict[str, Any]] = {}
    total_blobs = 0

    for owner, expected_pr in EXPECTED_PR_REFS.items():
        item = upstream[owner]
        if item.get("pull_request") != expected_pr:
            fail(f"{owner}: expected PR #{expected_pr}")

        expected_commit = item["commit_sha"]
        actual_commit = current_pr_head(expected_pr)
        if actual_commit != expected_commit:
            fail(
                f"{owner}: PR #{expected_pr} head moved; "
                f"expected {expected_commit}, got {actual_commit}"
            )

        for artifact in item["artifacts"]:
            path = artifact["path"]
            expected_blob = artifact["git_blob_sha"]
            content = fetch_pinned_blob(expected_commit, path)
            actual_blob = git_blob_sha(content)
            if actual_blob != expected_blob:
                fail(
                    f"{owner}/{artifact['role']}: Git blob mismatch; "
                    f"expected {expected_blob}, got {actual_blob}"
                )
            try:
                documents[f"{owner}:{artifact['role']}"] = json.loads(content)
            except json.JSONDecodeError as exc:
                fail(f"{owner}/{artifact['role']}: invalid JSON: {exc}")
            total_blobs += 1

        print(f"PASS: PR #{expected_pr} head matches pinned commit {expected_commit}")

    print(f"PASS: {total_blobs} exact upstream Git blobs")
    return documents


def schema_validate(
    instance: dict[str, Any],
    schema: dict[str, Any],
    label: str,
) -> None:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = sorted(validator.iter_errors(instance), key=lambda error: list(error.path))
    if errors:
        first = errors[0]
        fail(f"{label}: schema violation at {list(first.path)}: {first.message}")


def by_id(items: list[dict[str, Any]], field: str, label: str) -> dict[str, dict[str, Any]]:
    result = {item[field]: item for item in items}
    if len(result) != len(items):
        fail(f"{label}: duplicate {field}")
    return result


def verify_recovery_fixtures(docs: dict[str, dict[str, Any]]) -> None:
    inputs = docs["recovery_planner:recovery_inputs"]
    expected = docs["recovery_planner:independent_expected_plans"]
    schema = docs["recovery_planner:recovery_fixture_schema"]
    schema_validate(inputs, schema, "recovery input fixtures")

    input_cases = by_id(inputs["cases"], "case_id", "recovery inputs")
    expected_cases = by_id(expected["cases"], "case_id", "recovery expected plans")
    required = {f"REC-{index:03d}" for index in range(1, 8)}
    if set(input_cases) != required or set(expected_cases) != required:
        fail("recovery fixture identity set changed")

    rec001 = expected_cases["REC-001"]
    if rec001["status"] != "OPTIMAL_RECOVERY_PLANS":
        fail("REC-001 no longer has a feasible independent recovery plan")
    if rec001["minimum_cost_sets"] != [["mirror-b", "physical-c"]]:
        fail("REC-001 minimum-cost plan changed")
    if rec001["minimum_cardinality_sets"] != [
        ["mirror-b", "physical-c"],
        ["physical-c", "sensor-a"],
    ]:
        fail("REC-001 tied minimum-cardinality plans changed")

    rec002 = input_cases["REC-002"]
    if expected_cases["REC-002"]["status"] != "NO_ADMISSIBLE_RECOVERY_PLAN":
        fail("REC-002 shared failure domain must remain infeasible")
    if {
        domain
        for candidate in rec002["candidates"]
        for domain in candidate["failure_domains"]
    } != {"collector"}:
        fail("REC-002 shared collector failure domain changed")

    rec003 = input_cases["REC-003"]
    classes = set(rec003["independence_rules"][0]["required_source_classes"])
    if classes != {"authenticated-record", "direct-measurement"}:
        fail("REC-003 required source classes changed")
    if expected_cases["REC-003"]["minimum_cost_sets"] != [["record", "sensor"]]:
        fail("REC-003 expected independent source-class witness changed")

    rec004 = input_cases["REC-004"]["obligations"]
    expected_obligations = {
        "kind": "all",
        "items": [
            {"kind": "atom", "atom_id": "authority.current"},
            {
                "kind": "any",
                "items": [
                    {"kind": "atom", "atom_id": "effect.record"},
                    {"kind": "atom", "atom_id": "effect.direct-observation"},
                ],
            },
        ],
    }
    if rec004 != expected_obligations:
        fail("REC-004 typed authority plus alternative-effect obligations changed")
    if expected_cases["REC-004"]["minimum_cost_sets"] != [["authority", "record"]]:
        fail("REC-004 expected minimum-cost plan changed")
    if expected_cases["REC-004"]["minimum_cardinality_sets"] != [
        ["authority", "direct"],
        ["authority", "record"],
    ]:
        fail("REC-004 tied minimum-cardinality plans changed")

    if expected_cases["REC-006"]["status"] != "NO_ADMISSIBLE_RECOVERY_PLAN":
        fail("REC-006 shared provenance root must remain infeasible")
    if expected_cases["REC-007"]["status"] != "NO_ADMISSIBLE_RECOVERY_PLAN":
        fail("REC-007 unavailable required source class must remain infeasible")
    if expected.get("oracle_method") != "independently_authored_exhaustive_subset_enumeration":
        fail("recovery expected-plan oracle method changed")

    print("PASS: 7 recovery cases, typed obligations, source constraints and expected plans")


def verify_decision_fixtures(docs: dict[str, dict[str, Any]]) -> None:
    cases = docs["decision_sufficiency:decision_worlds_probes_and_expected_modes"]
    schema = docs["decision_sufficiency:decision_schema"]
    schema_validate(cases, schema, "decision-sufficiency fixtures")
    indexed = by_id(cases["cases"], "id", "decision-sufficiency fixtures")

    sensitive = indexed["retry-collapse-decision-sensitive"]
    if sensitive["expected"]["mode"] != "ACQUIRE":
        fail("decision-sensitive case no longer acquires evidence")
    if sensitive["expected"]["probe_id"] != "request_attempt_trace":
        fail("decision-sensitive case probe changed")
    if sensitive["expected"]["decision_value"] != 2:
        fail("decision-sensitive worst-case decision value changed")
    probe = next(
        item for item in sensitive["probes"]
        if item["id"] == "request_attempt_trace"
    )
    if not (
        probe["authorized"]
        and probe["current"]
        and probe["scope_complete"]
        and probe["source_relationship"] == "independent"
    ):
        fail("request-attempt probe admission conditions changed")
    outcome_ids = {outcome["id"] for outcome in probe["outcomes"]}
    if outcome_ids != {"retry-feedback-confirmed", "quota-only-confirmed"}:
        fail("request-attempt outcome partitions changed")

    invariant = indexed["mechanism-identification-with-invariant-action"]
    if (
        invariant["expected"]["mode"] != "STOP"
        or invariant["expected"]["action_id"] != "retain_safe_retry_limit"
        or invariant["expected"]["decision_value"] != 0
    ):
        fail("decision-invariant stop control changed")

    shared = indexed["shared-failure-domain-is-not-independent"]
    shared_probe = shared["probes"][0]
    if (
        shared["expected"]["mode"] != "ESCALATE"
        or shared_probe["source_relationship"] != "shared_failure_domain"
    ):
        fail("shared-failure-domain decision control changed")

    print("PASS: 9 decision-sufficiency cases and decision-changing / invariant / correlated controls")


def verify_attempt_history_fixtures(docs: dict[str, dict[str, Any]]) -> None:
    cases = docs["attempt_history:attempt_history_cases"]
    schema = docs["attempt_history:attempt_history_schema"]
    schema_validate(cases, schema, "attempt-history fixtures")
    indexed = by_id(cases["cases"], "case_id", "attempt-history fixtures")

    incomplete = indexed["ITOPS-AH-003"]
    if (
        incomplete["history"]["status"] != "INCOMPLETE"
        or incomplete["expected_next_step"] != "HOLD_FOR_RECONCILIATION"
    ):
        fail("AH-003 incomplete history must remain a reconciliation hold")

    retry = indexed["ITOPS-AH-005"]
    evidence = retry["evidence"]
    if not (
        retry["history"]["status"] == "COMPLETE_FOR_SCOPE"
        and retry["history"]["cursor_complete"]
        and retry["history"]["gap_count"] == 0
        and retry["history"]["retention_covers_start"]
        and not retry["history"]["backfill_pending"]
        and retry["expected_next_step"] == "RETRY_SAME_REQUEST_KEY"
        and retry["retry_basis"]["idempotency_state"] == "VERIFIED_SAME_KEY"
        and len(retry["attempts"]) == 1
        and len(evidence) == 1
        and evidence[0]["result"] == "not_applied"
        and evidence[0]["independence"] == "qualified_independent"
        and evidence[0]["freshness"] == "current"
        and evidence[0]["attempt_id"] == retry["attempts"][0]["attempt_id"]
        and evidence[0]["request_digest"] == retry["operation"]["request_digest"]
        and retry["retry_basis"]["no_effect_evidence_id"] == evidence[0]["evidence_id"]
    ):
        fail("AH-005 exact qualified no-effect retry contract changed")

    shared = indexed["ITOPS-AH-007"]
    if not (
        shared["expected_next_step"] == "HOLD_FOR_RECONCILIATION"
        and shared["evidence"][0]["independence"] == "shared_dependency"
        and shared["evidence"][0]["dependency_group"]
        == shared["history"]["provider_dependency_group"]
    ):
        fail("AH-007 shared observer/provider dependency control changed")

    frontier = indexed["ITOPS-AH-012"]
    prior = frontier["prior_frontier"]
    if not (
        frontier["expected_next_step"] == "DO_NOT_RETRY"
        and prior["expected_next_step"] == "HOLD_FOR_RECONCILIATION"
        and prior["known_attempt_ids"] == []
        and prior["known_evidence_ids"] == ["ev-12-prior"]
    ):
        fail("AH-012 prior knowledge-frontier projection changed")
    attempt = frontier["attempts"][0]
    late_evidence = next(item for item in frontier["evidence"] if item["evidence_id"] == "ev-12")
    prior_evidence = next(item for item in frontier["evidence"] if item["evidence_id"] == "ev-12-prior")
    if not (
        attempt["recorded_at"] > prior["as_of"]
        and prior_evidence["observed_at"] <= prior["as_of"]
        and late_evidence["observed_at"] > prior["as_of"]
    ):
        fail("AH-012 delayed-event versus knowledge-time ordering changed")

    print("PASS: 18 attempt-history cases and incomplete / retry / common-cause / prior-frontier controls")


def main() -> int:
    try:
        manifest = load(DEFAULT_DEPENDENCIES)
        documents = verify_pinned_objects(manifest)
        verify_recovery_fixtures(documents)
        verify_decision_fixtures(documents)
        verify_attempt_history_fixtures(documents)
    except (ValueError, KeyError, TypeError, StopIteration) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1

    print("PASS: adapter references resolve against exact upstream source artifacts")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
