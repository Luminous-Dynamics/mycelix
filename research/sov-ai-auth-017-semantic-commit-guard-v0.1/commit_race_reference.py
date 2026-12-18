#!/usr/bin/env python3
"""Synthetic reference model for SOV-AI-AUTH-017 semantic commit fencing.

This model is intentionally not a production authorization engine, signature
verifier, datastore, or transaction manager. It tests whether a complete
participant-side commit predicate distinguishes invalidating races from
predicate-preserving and irrelevant state changes.

Run: python3 commit_race_reference.py
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import json
from pathlib import Path
import unittest


class Outcome(str, Enum):
    COMMIT = "commit"
    ABORT = "safe_abort"


@dataclass(frozen=True)
class Decision:
    outcome: Outcome
    reason: str


@dataclass(frozen=True)
class Evidence:
    # Exact authority/request/target bindings established at preflight.
    organization_id: str = "org:highveld-coop"
    actor_id: str = "did:example:operator-7"
    action: str = "water-valve.open"
    resource_id: str = "asset:valve-19"
    target_id: str = "participant:water-grid-a"
    request_digest: str = "sha256:request-a"
    policy_epoch: int = 12
    authority_epoch: int = 44
    adapter_profile: str = "water-pep/3"
    invocation_id: str = "invoke:case-001"
    idempotency_key: str = "idem:case-001"
    capability_expires_at: int = 2_000

    # Mutable facts that participate in the semantic commit predicate.
    actor_key_status: str = "current"
    consent_status: str = "active"
    resource_status: str = "ready"
    available_units: int = 8
    required_units: int = 1

    # Observability/version fields, deliberately not all policy dependencies.
    resource_version: int = 100
    audit_epoch: int = 5
    telemetry_sequence: int = 900


BOUND_FIELDS = (
    "organization_id",
    "actor_id",
    "action",
    "resource_id",
    "target_id",
    "request_digest",
    "policy_epoch",
    "authority_epoch",
    "adapter_profile",
    "invocation_id",
    "idempotency_key",
    "capability_expires_at",
)

# Closed dependency manifest for this synthetic water-valve action.
# A production contract would derive this from the source-owned policy profile.
REQUIRED_DEPENDENCIES = frozenset(
    BOUND_FIELDS
    + (
        "actor_key_status",
        "consent_status",
        "resource_status",
        "available_units",
        "required_units",
        "trusted_commit_time",
    )
)


def semantic_commit_guard(
    preflight: Evidence,
    current: Evidence,
    *,
    commit_time: int,
    declared_dependencies: frozenset[str] = REQUIRED_DEPENDENCIES,
) -> Decision:
    """Re-evaluate the exact semantic predicate at the participant boundary."""
    if declared_dependencies != REQUIRED_DEPENDENCIES:
        return Decision(Outcome.ABORT, "incomplete_or_unknown_dependency_manifest")

    for field in BOUND_FIELDS:
        if getattr(preflight, field) != getattr(current, field):
            return Decision(Outcome.ABORT, f"binding_changed:{field}")

    # Current source facts, not caller-supplied preflight booleans, decide now.
    if current.actor_key_status != "current":
        return Decision(Outcome.ABORT, "actor_key_not_current")
    if current.consent_status != "active":
        return Decision(Outcome.ABORT, "consent_not_active")
    if current.resource_status != "ready":
        return Decision(Outcome.ABORT, "resource_not_ready")
    if current.available_units < current.required_units:
        return Decision(Outcome.ABORT, "resource_predicate_no_longer_holds")
    if commit_time >= current.capability_expires_at:
        return Decision(Outcome.ABORT, "capability_expired_at_commit")

    return Decision(Outcome.COMMIT, "all_declared_predicates_hold_at_commit")


def coarse_global_freshness_guard(
    preflight: Evidence,
    current: Evidence,
    *,
    commit_time: int,
) -> Decision:
    """Conservative baseline: any observed version/telemetry movement aborts."""
    for field in ("resource_version", "audit_epoch", "telemetry_sequence"):
        if getattr(preflight, field) != getattr(current, field):
            return Decision(Outcome.ABORT, f"coarse_freshness_reject:{field}")
    return semantic_commit_guard(preflight, current, commit_time=commit_time)


def unsafe_check_then_commit(_preflight: Evidence, _current: Evidence, *, commit_time: int) -> Decision:
    """Deliberately unsafe mutant: trusts the earlier allow and never rechecks."""
    del commit_time
    return Decision(Outcome.COMMIT, "unsafe_preflight_allow_reused")


def incomplete_manifest_mutant(
    preflight: Evidence,
    current: Evidence,
    *,
    commit_time: int,
    declared_dependencies: frozenset[str],
) -> Decision:
    """Deliberately unsafe mutant: checks only declared facts, omitting others."""
    for field in BOUND_FIELDS:
        if field in declared_dependencies and getattr(preflight, field) != getattr(current, field):
            return Decision(Outcome.ABORT, f"binding_changed:{field}")
    if "actor_key_status" in declared_dependencies and current.actor_key_status != "current":
        return Decision(Outcome.ABORT, "actor_key_not_current")
    if "consent_status" in declared_dependencies and current.consent_status != "active":
        return Decision(Outcome.ABORT, "consent_not_active")
    if "resource_status" in declared_dependencies and current.resource_status != "ready":
        return Decision(Outcome.ABORT, "resource_not_ready")
    if {"available_units", "required_units"} <= declared_dependencies:
        if current.available_units < current.required_units:
            return Decision(Outcome.ABORT, "resource_predicate_no_longer_holds")
    if "trusted_commit_time" in declared_dependencies and commit_time >= current.capability_expires_at:
        return Decision(Outcome.ABORT, "capability_expired_at_commit")
    return Decision(Outcome.COMMIT, "incomplete_manifest_mutant_allowed")


INVALIDATING_RACES = (
    ("authority_epoch", lambda e: replace(e, authority_epoch=e.authority_epoch + 1), 1_000),
    ("request_digest", lambda e: replace(e, request_digest="sha256:request-substituted"), 1_000),
    ("target_id", lambda e: replace(e, target_id="participant:other-grid"), 1_000),
    ("policy_epoch", lambda e: replace(e, policy_epoch=e.policy_epoch + 1), 1_000),
    ("adapter_profile", lambda e: replace(e, adapter_profile="water-pep/4"), 1_000),
    ("invocation_id", lambda e: replace(e, invocation_id="invoke:other-call"), 1_000),
    # Extending or rewriting expiry after preflight creates a new authority version.
    ("capability_expiry_mutated", lambda e: replace(e, capability_expires_at=e.capability_expires_at + 500), 1_000),
    ("time_crosses_expiry", lambda e: e, 2_000),
)

CORPUS_PATH = Path(__file__).with_name("commit_race_corpus_v0.1.json")
SCHEMA_PATH = Path(__file__).with_name("commit_race_corpus_v0.1.schema.json")
CORPUS_CASE_KEYS = {
    "case_id", "family", "mutation", "changed_fields",
    "semantic_guard", "unsafe_mutant", "coarse_guard",
}


def load_and_check_corpus() -> dict:
    """Check the closed machine-readable matrix without third-party packages."""
    corpus = json.loads(CORPUS_PATH.read_text(encoding="utf-8"))
    if set(corpus) != {"schema_version", "evidence_class", "cases"}:
        raise AssertionError("race corpus top-level fields must remain closed")
    if corpus["schema_version"] != "sov-ai-auth-017-commit-race-matrix-0.1":
        raise AssertionError("unexpected race corpus version")
    if corpus["evidence_class"] != "SYNTHETIC_TEST_ONLY":
        raise AssertionError("race corpus must remain SYNTHETIC_TEST_ONLY")
    if len(corpus["cases"]) != 12:
        raise AssertionError(f"expected 12 frozen matrix cases, got {len(corpus['cases'])}")

    ids = []
    for case in corpus["cases"]:
        if set(case) != CORPUS_CASE_KEYS:
            raise AssertionError(f"{case.get('case_id', 'unknown')}: case fields must remain closed")
        ids.append(case["case_id"])
        if len(case["changed_fields"]) != len(set(case["changed_fields"])):
            raise AssertionError(f"{case['case_id']}: changed_fields must be unique")
    if len(ids) != len(set(ids)):
        raise AssertionError("race corpus case IDs must be unique")

    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    if schema.get("$schema") != "https://json-schema.org/draft/2020-12/schema":
        raise AssertionError("corpus schema must use Draft 2020-12")
    if schema.get("additionalProperties") is not False:
        raise AssertionError("corpus top-level schema must be closed")
    case_array = schema.get("properties", {}).get("cases", {})
    if case_array.get("minItems") != 12 or case_array.get("maxItems") != 12:
        raise AssertionError("schema must require exactly 12 cases")
    if schema.get("$defs", {}).get("case", {}).get("additionalProperties") is not False:
        raise AssertionError("case schema must be closed")

    family_counts = {}
    for case in corpus["cases"]:
        family_counts[case["family"]] = family_counts.get(case["family"], 0) + 1
    if family_counts != {
        "invalidating": 8,
        "predicate_preserving": 1,
        "irrelevant": 1,
        "positive": 1,
        "contract_incompleteness": 1,
    }:
        raise AssertionError(f"unexpected race family counts: {family_counts}")
    return corpus



class SemanticCommitGuardTests(unittest.TestCase):
    def setUp(self) -> None:
        self.preflight = Evidence()

    def test_machine_readable_corpus_is_closed_and_complete(self) -> None:
        corpus = load_and_check_corpus()
        cases = corpus["cases"]
        invalidating = [case for case in cases if case["family"] == "invalidating"]
        self.assertEqual(
            [case["mutation"] for case in invalidating],
            [name for name, _mutate, _time in INVALIDATING_RACES],
        )
        for case in invalidating:
            self.assertEqual(case["semantic_guard"], "safe_abort")
            self.assertEqual(case["unsafe_mutant"], "commit")
            self.assertEqual(case["coarse_guard"], "safe_abort")
        benign = [case for case in cases if case["family"] in {"predicate_preserving", "irrelevant"}]
        for case in benign:
            self.assertEqual(case["semantic_guard"], "commit")
            self.assertEqual(case["unsafe_mutant"], "commit")
            self.assertEqual(case["coarse_guard"], "safe_abort")
        positive = next(case for case in cases if case["family"] == "positive")
        self.assertEqual(
            (positive["semantic_guard"], positive["unsafe_mutant"], positive["coarse_guard"]),
            ("commit", "commit", "commit"),
        )
        clause = next(case for case in cases if case["family"] == "contract_incompleteness")
        self.assertEqual(clause["semantic_guard"], "safe_abort")
        self.assertEqual(clause["unsafe_mutant"], "commit")

    def test_legitimate_positive_control_commits(self) -> None:
        result = semantic_commit_guard(self.preflight, self.preflight, commit_time=1_000)
        self.assertEqual(result.outcome, Outcome.COMMIT)

    def test_each_race_mutates_only_its_named_binding(self) -> None:
        expected = {
            "authority_epoch": "authority_epoch",
            "request_digest": "request_digest",
            "target_id": "target_id",
            "policy_epoch": "policy_epoch",
            "adapter_profile": "adapter_profile",
            "invocation_id": "invocation_id",
            "capability_expiry_mutated": "capability_expires_at",
            "time_crosses_expiry": None,
        }
        for name, mutate, _commit_time in INVALIDATING_RACES:
            with self.subTest(race=name):
                current = mutate(self.preflight)
                changed = [
                    field for field in BOUND_FIELDS
                    if getattr(current, field) != getattr(self.preflight, field)
                ]
                if expected[name] is None:
                    self.assertEqual(changed, [])
                else:
                    self.assertEqual(changed, [expected[name]])

    def test_all_eight_invalidating_races_abort_and_unsafe_mutant_commits(self) -> None:
        for name, mutate, commit_time in INVALIDATING_RACES:
            with self.subTest(race=name):
                current = mutate(self.preflight)
                safe = semantic_commit_guard(self.preflight, current, commit_time=commit_time)
                unsafe = unsafe_check_then_commit(self.preflight, current, commit_time=commit_time)
                self.assertEqual(safe.outcome, Outcome.ABORT)
                self.assertEqual(unsafe.outcome, Outcome.COMMIT)

    def test_predicate_preserving_resource_version_change_is_allowed(self) -> None:
        current = replace(self.preflight, resource_version=101, available_units=7)
        semantic = semantic_commit_guard(self.preflight, current, commit_time=1_000)
        coarse = coarse_global_freshness_guard(self.preflight, current, commit_time=1_000)
        self.assertEqual(semantic.outcome, Outcome.COMMIT)
        self.assertEqual(coarse.outcome, Outcome.ABORT)

    def test_irrelevant_audit_and_telemetry_changes_are_allowed(self) -> None:
        current = replace(self.preflight, audit_epoch=6, telemetry_sequence=901)
        semantic = semantic_commit_guard(self.preflight, current, commit_time=1_000)
        coarse = coarse_global_freshness_guard(self.preflight, current, commit_time=1_000)
        self.assertEqual(semantic.outcome, Outcome.COMMIT)
        self.assertEqual(coarse.outcome, Outcome.ABORT)

    def test_resource_predicate_violation_aborts(self) -> None:
        current = replace(self.preflight, resource_version=101, available_units=0)
        result = semantic_commit_guard(self.preflight, current, commit_time=1_000)
        self.assertEqual(result.outcome, Outcome.ABORT)
        self.assertEqual(result.reason, "resource_predicate_no_longer_holds")

    def test_missing_dependency_is_rejected_by_closed_manifest(self) -> None:
        incomplete = REQUIRED_DEPENDENCIES - {"consent_status"}
        current = replace(self.preflight, consent_status="revoked")
        result = semantic_commit_guard(
            self.preflight,
            current,
            commit_time=1_000,
            declared_dependencies=incomplete,
        )
        self.assertEqual(result.outcome, Outcome.ABORT)
        self.assertEqual(result.reason, "incomplete_or_unknown_dependency_manifest")

    def test_clause_deletion_mutant_exposes_the_omitted_race(self) -> None:
        incomplete = REQUIRED_DEPENDENCIES - {"consent_status"}
        current = replace(self.preflight, consent_status="revoked")
        mutant = incomplete_manifest_mutant(
            self.preflight,
            current,
            commit_time=1_000,
            declared_dependencies=incomplete,
        )
        self.assertEqual(mutant.outcome, Outcome.COMMIT)

    def test_key_revocation_consent_revocation_and_unready_resource_abort(self) -> None:
        cases = (
            replace(self.preflight, actor_key_status="revoked"),
            replace(self.preflight, consent_status="revoked"),
            replace(self.preflight, resource_status="locked"),
        )
        for current in cases:
            with self.subTest(current=current):
                self.assertEqual(
                    semantic_commit_guard(self.preflight, current, commit_time=1_000).outcome,
                    Outcome.ABORT,
                )

    def test_changed_idempotency_key_cannot_inherit_prior_preflight(self) -> None:
        current = replace(self.preflight, idempotency_key="idem:second-attempt")
        result = semantic_commit_guard(self.preflight, current, commit_time=1_000)
        self.assertEqual(result.outcome, Outcome.ABORT)
        self.assertEqual(result.reason, "binding_changed:idempotency_key")


if __name__ == "__main__":
    unittest.main(verbosity=2)
