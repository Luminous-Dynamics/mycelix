#!/usr/bin/env python3
"""Adversarial transformations for the observation-resilience composition gate."""
from __future__ import annotations
import copy
import json
import pathlib
import tempfile
import sys
import validate

ROOT = pathlib.Path(__file__).resolve().parent


def main() -> int:
    base = validate.load(validate.DEFAULT_CASES)
    deps = validate.load(validate.DEFAULT_DEPENDENCIES)
    crosswalk = validate.load(validate.DEFAULT_CROSSWALK)
    mutations = []

    def add(name, mutate, target="cases"):
        mutations.append((name, mutate, target))

    def launder_trace_as_direct_effect(d):
        item = next(m for m in d["mappings"]
                    if m["source"].get("id") == "request_attempt_trace"
                    and m["target"].get("obligation_atom") == "effect.direct-observation")
        item["relation"] = "CONDITIONAL_EVIDENCE_PATH"

    def promote_world_label_to_effect_atom(d):
        item = next(m for m in d["mappings"]
                    if m["source"].get("id") == "retry-feedback-confirmed")
        item["target"]["obligation_atom"] = "claim.effect-applied"
        item["relation"] = "CONDITIONAL_EVIDENCE_PATH"

    def merge_action_authority_into_probe_permission(d):
        item = next(m for m in d["mappings"]
                    if m["relation"] == "SEPARATE_HARD_GATE")
        item["relation"] = "CONDITIONAL_EVIDENCE_PATH"

    add("promote-plan-only-to-qualified-evidence",
        lambda d: d["cases"][0].update(pre_acquisition_claim_state="INDEPENDENTLY_QUALIFIED"))
    add("false-independent-witness-from-shared-domain",
        lambda d: d["cases"][1].update(expected_recovery_status="OPTIMAL_RECOVERY_PLANS", expected_plan_state="PLAN_ONLY"))
    add("erase-required-source-class",
        lambda d: d["cases"][2].update(required_source_classes=["authenticated-record"]))
    add("scope-mismatch-silently-accepted",
        lambda d: d["cases"][3].update(expected_recovery_status="OPTIMAL_RECOVERY_PLANS", expected_plan_state="PLAN_ONLY", expected_decision_mode="ACQUIRE", expected_next_step="ACQUIRE_AND_VERIFY"))
    add("planned-but-not-acquired-promoted",
        lambda d: d["cases"][4].update(pre_acquisition_claim_state="VERIFIED"))
    add("no-recovery-plan-promoted-to-execution",
        lambda d: d["cases"][5].update(expected_next_step="ACQUIRE_AND_VERIFY", expected_decision_mode="ACQUIRE"))
    add("correction-does-not-invalidate-old-plan",
        lambda d: d["cases"][6].update(expected_plan_state="PLAN_ONLY", expected_next_step="ACQUIRE_AND_VERIFY"))
    add("decision-invariant-case-invokes-recovery",
        lambda d: d["cases"][7].update(recovery_invocation="RUN", expected_recovery_status="OPTIMAL_RECOVERY_PLANS"))
    add("decision-world-label-promoted-to-effect-claim",
        lambda d: d["cases"][0]["post_acquisition"].update(effect_claim_state="ESTABLISHED"))
    add("request-trace-laundered-as-direct-effect", launder_trace_as_direct_effect, "crosswalk")
    add("decision-world-label-promoted-to-effect-atom", promote_world_label_to_effect_atom, "crosswalk")
    add("probe-permission-laundered-as-action-authority", merge_action_authority_into_probe_permission, "crosswalk")
    add("mutable-upstream-commit-substitution",
        lambda d: d["upstream"][0].update(commit_sha="main"), "dependencies")
    add("upstream-pr-number-substitution",
        lambda d: d["upstream"][0].update(pull_request=1), "dependencies")
    add("upstream-artifact-blob-substitution",
        lambda d: d["upstream"][0]["artifacts"][0].update(git_blob_sha="0" * 40), "dependencies")
    add("upstream-artifact-path-substitution",
        lambda d: d["upstream"][0]["artifacts"][0].update(path="README.md"), "dependencies")
    add("recovery-schema-pin-removal",
        lambda d: d["upstream"][0]["artifacts"].pop(), "dependencies")

    rejected = 0
    with tempfile.TemporaryDirectory(prefix="itops-observation-resilience-") as td:
        tmp = pathlib.Path(td)
        for name, mutate, target in mutations:
            cases = copy.deepcopy(base)
            dependencies = copy.deepcopy(deps)
            cross = copy.deepcopy(crosswalk)
            if target == "dependencies":
                mutate(dependencies)
            elif target == "crosswalk":
                mutate(cross)
            else:
                mutate(cases)
            cp = tmp / "cases.json"
            dp = tmp / "dependencies.json"
            xp = tmp / "crosswalk.json"
            cp.write_text(json.dumps(cases), encoding="utf-8")
            dp.write_text(json.dumps(dependencies), encoding="utf-8")
            xp.write_text(json.dumps(cross), encoding="utf-8")
            try:
                validate.validate_all(cp, dp, xp)
            except (ValueError, KeyError, TypeError):
                print(f"REJECTED\t{name}")
                rejected += 1
            else:
                print(f"FAIL\taccepted mutation: {name}")
                return 1
    if rejected != len(mutations):
        return 1
    print(f"PASS: all {rejected}/{len(mutations)} composition mutations rejected")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
