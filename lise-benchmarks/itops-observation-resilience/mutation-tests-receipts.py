#!/usr/bin/env python3
"""Adversarial semantic mutations for the stage-separated receipt verifier."""
from __future__ import annotations

import copy
import sys

import receipt_reference
import verify_receipts


def reseal(receipt):
    """Recompute public fixture digests after an intentional semantic mutation."""
    previous = None
    for stage in receipt["stages"]:
        stage["payload_digest"] = receipt_reference.digest(stage["payload"])
        stage["consumes"] = [previous] if previous else []
        stage["stage_digest"] = receipt_reference.digest(
            {key: value for key, value in stage.items() if key != "stage_digest"}
        )
        previous = stage["stage_digest"]


def main() -> int:
    base_cases = receipt_reference.build_fixtures()["cases"]
    base = next(case["receipt"] for case in base_cases if case["case_id"] == "RCP-001")
    mutations = []

    def add(name, mutate, expected):
        mutations.append((name, mutate, expected))

    def provider_ack_laundering(r):
        p = r["stages"][3]["payload"]
        p["evidence_kind"] = "PROVIDER_ACK"
        p["source_relationship"] = "PROVIDER_REPORTED_ONLY"
        p["coverage"] = "UNKNOWN"
        p["qualified_predicates"] = []

    def action_denominator_drift(r):
        r["stages"][5]["payload"]["action_ids"] = ["repair-retry-policy", "unlisted-action"]

    def unknown_execution(r):
        r["stages"][6]["payload"]["result"] = "UNKNOWN"

    def missing_operation(r):
        r["stages"][7]["payload"]["records"].pop()
        r["stages"][7]["payload"]["result"] = "INCOMPLETE"

    def duplicate_effect(r):
        r["stages"][6]["payload"]["duplicate_effect"] = True
        r["stages"][7]["payload"]["result"] = "INVALID"
        r["stages"][7]["payload"]["records"][0]["outcome"] = "DuplicateEffect"

    def postcondition_failure(r):
        r["stages"][8]["payload"]["checks"]["functional_behavior"] = False
        r["stages"][8]["payload"]["result"] = "FAILED"
        r["stages"][8]["status"] = "REJECTED"

    def self_certifying_postcondition(r):
        s = r["stages"][8]
        s["producer_id"] = "executor"
        s["verifier_id"] = "executor"
        s["verifier_independence"] = "SHARED_DEPENDENCY"
        s["payload"]["verifier_independence"] = "SHARED_DEPENDENCY"

    def unknown_source_lineage(r):
        r["stages"][3]["payload"]["source_relationship"] = "UNKNOWN"
        r["stages"][3]["payload"]["status"] = "INDETERMINATE"
        r["stages"][3]["status"] = "INDETERMINATE"

    def wrong_acquired_artifact(r):
        r["stages"][3]["payload"]["artifact_digests"] = [
            receipt_reference.label_digest("attacker-substituted-artifact")
        ]

    def wrong_attempt_binding(r):
        r["stages"][7]["payload"]["records"][0]["attempt_id"] = "different-attempt"

    def duplicate_outcome_record(r):
        r["stages"][7]["payload"]["records"].append(
            copy.deepcopy(r["stages"][7]["payload"]["records"][0])
        )

    def remove_outcome_independence(r):
        s = r["stages"][7]
        s["verifier_independence"] = "SHARED_DEPENDENCY"

    def change_scope_binding(r):
        r["stages"][3]["binding_digest"] = receipt_reference.label_digest("wrong-scope-binding")

    def change_observed_subject(r):
        r["stages"][8]["payload"]["observed_subject_digest"] = receipt_reference.label_digest("other-service")

    def corrupt_stage_digest(r):
        r["stages"][4]["stage_digest"] = "0" * 64

    def erase_postcondition_horizon(r):
        r["stages"][8]["payload"]["observation_horizon_seconds"] = 0

    add("provider-ack-laundered-as-independent", provider_ack_laundering, "INDETERMINATE")
    add("action-denominator-drift", action_denominator_drift, "INVALID")
    add("unknown-execution-coerced-to-success", unknown_execution, "INDETERMINATE")
    add("missing-offered-operation", missing_operation, "OUTCOME_INCOMPLETE")
    add("duplicate-effect", duplicate_effect, "INVALID")
    add("postcondition-failure-hidden", postcondition_failure, "FAILED")
    add("self-certifying-postcondition", self_certifying_postcondition, "INDETERMINATE")
    add("unknown-source-lineage", unknown_source_lineage, "INDETERMINATE")
    add("wrong-acquired-artifact-link", wrong_acquired_artifact, "INDETERMINATE")
    add("attempt-id-substitution", wrong_attempt_binding, "INDETERMINATE")
    add("duplicate-outcome-record", duplicate_outcome_record, "INVALID")
    add("outcome-verifier-shares-dependency", remove_outcome_independence, "INDETERMINATE")
    add("scope-binding-substitution", change_scope_binding, "INVALID")
    add("postcondition-subject-substitution", change_observed_subject, "INDETERMINATE")
    add("stage-digest-tampering", corrupt_stage_digest, "INVALID")
    add("zero-postcondition-observation-horizon", erase_postcondition_horizon, "INDETERMINATE")

    rejected = 0
    for name, mutate, expected in mutations:
        receipt = copy.deepcopy(base)
        mutate(receipt)
        if name != "stage-digest-tampering":
            reseal(receipt)
        actual, _ = verify_receipts.classify(receipt)
        if actual != expected:
            print(f"FAIL\t{name}\texpected={expected}\tactual={actual}")
            return 1
        print(f"REJECTED\t{name}\t{actual}")
        rejected += 1

    print(f"PASS: all {rejected}/{len(mutations)} receipt mutations rejected or safely downgraded")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
