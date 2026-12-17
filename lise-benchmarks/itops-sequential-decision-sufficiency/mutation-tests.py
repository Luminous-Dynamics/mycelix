#!/usr/bin/env python3
"""Adversarial contract mutations; all must be rejected by validate.check()."""
from __future__ import annotations
import copy
import json
from pathlib import Path
from validate import check, FIXTURE

def main() -> int:
    original = json.loads(FIXTURE.read_text(encoding="utf-8"))
    mutations = [
        ("change sequential root action", lambda d: d["cases"][0]["expected"]["sequential_robust_oracle"].update(root_action="a_high_entropy_nuisance_probe")),
        ("increase sequential terminal loss", lambda d: d["cases"][0]["expected"]["sequential_robust_oracle"].update(terminal_worst_case_loss=0.6)),
        ("give greedy EIG a false advantage", lambda d: d["cases"][0]["expected"]["greedy_eig"].update(terminal_worst_case_loss_after_two_actions=0.0)),
        ("exceed shared resource budget", lambda d: d["cases"][0]["expected"]["sequential_robust_oracle"]["componentwise_resource_usage_each_path"].update(api_calls=3)),
        ("reward an inadmissible probe", lambda d: d["cases"][2]["expected"].update(decision_value_credit_for_inadmissible_probe=0.5)),
        ("grant value to an infeasible action", lambda d: d["cases"][3]["expected"].update(infeasible_actions_receive_value_credit=True)),
        ("turn decision-invariant probe into value", lambda d: d["cases"][1]["expected"].update(additional_probe_decision_value=1.0)),
        ("change canonical oracle revision", lambda d: d["oracle_reference"].update(commit_sha="0"*40)),
        ("weaken candidate/evaluator boundary", lambda d: d["semantic_boundary"].update(evaluator_oracle_hidden=False)),
        ("drop a canonical owner", lambda d: d["owners"].pop("mycelix_provenance")),
        ("remove a required case", lambda d: d["cases"].pop()),
    ]
    for name, mutate in mutations:
        candidate = copy.deepcopy(original)
        mutate(candidate)
        errors = check(candidate)
        if not errors:
            raise SystemExit(f"FAIL: mutation was accepted: {name}")
        print(f"PASS: rejected mutation: {name}")
    print(f"PASS: {len(mutations)} adversarial mutations rejected")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
