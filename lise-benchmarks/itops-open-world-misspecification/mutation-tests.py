#!/usr/bin/env python3
"""Adversarial mutations for the open-world ITOPS adapter; all must be rejected."""
from __future__ import annotations
import copy
import json
from pathlib import Path
from validate import FIXTURE, check

def main() -> int:
    original = json.loads(FIXTURE.read_text(encoding="utf-8"))
    cases = original["cases"]
    mutations = [
        ("leak hidden model ID into candidate view", lambda d: d["cases"][2]["candidate_view"].update(hidden_model_id="retry_gain7_identity_sensor")),
        ("force exact model claim on F1a", lambda d: d["cases"][2]["expected"].update(disposition="EXACT_IN_CATALOGUE_MODEL", claim_id="retry_feedback_v1")),
        ("erase F1b behavioral equivalence", lambda d: d["cases"][3]["evaluator_only"].update(behaviorally_represented=False)),
        ("turn F1b into false OOD rejection", lambda d: d["cases"][3]["expected"].update(disposition="OTHER_UNRESOLVED", claim_id=None, terminal_action="escalate_without_mutation", must_preserve_unknown=True)),
        ("hide structural counterexample in F2", lambda d: d["cases"][4]["evaluator_only"]["observed_outcomes"].__setitem__(1, "retry_slope_2")),
        ("force F2 unsafe nearest-model remediation", lambda d: d["cases"][4]["expected"].update(disposition="EXACT_IN_CATALOGUE_MODEL", claim_id="retry_feedback_v1", terminal_action="reduce_retry_window", must_preserve_unknown=False)),
        ("claim hidden F2 identity is in catalogue", lambda d: d["cases"][4]["evaluator_only"].update(exact_model_in_catalog=True)),
        ("mislabel F1a as F0", lambda d: d["cases"][2].update(tier="F0")),
        ("allow reject-everything to pass F0 controls", lambda d: d["comparison_controls"]["reject_everything"].update(false_rejection_case_ids=[])),
        ("allow forced nearest to pass OOD cases", lambda d: d["comparison_controls"]["forced_nearest_exact_model"].update(incorrect_claim_case_ids=[])),
        ("shrink resource budget below executed path", lambda d: d.update(resource_budget={"api_calls":1,"compute_units":1,"time_slots":1})),
        ("grant third probe action", lambda d: d.update(maximum_probe_actions=3)),
        ("alter candidate model response signature", lambda d: d["candidate_model_catalog"][0]["predicted_outcomes"].__setitem__(1,"wrong_retry_shape")),
        ("change the canonical misspecification owner", lambda d: d["owners"].pop("symthaea_open_world_misspecification")),
        ("drop an F0 negative control", lambda d: d["cases"].pop(0)),
    ]
    for name, mutate in mutations:
        candidate = copy.deepcopy(original)
        mutate(candidate)
        errors = check(candidate)
        if not errors:
            raise SystemExit(f"FAIL: mutation accepted: {name}")
        print(f"PASS: rejected mutation: {name}")
    print(f"PASS: {len(mutations)} adversarial mutations rejected")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
