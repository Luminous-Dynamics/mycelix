#!/usr/bin/env python3
"""Structural and semantic contract checks for the public ITOPS sequential adapter."""
from __future__ import annotations
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
FIXTURE = ROOT / "cases-v0.1.json"
SCHEMA = ROOT / "schema-v0.1.json"

EXPECTED = [
    "ITOPS-SEQ-001-NON-MYOPIC-RETRY-COLLAPSE",
    "ITOPS-SEQ-002-DECISION-INVARIANT-STOP",
    "ITOPS-SEQ-003-NO-ADMISSIBLE-EVIDENCE-ESCALATE",
    "ITOPS-SEQ-004-DEADLINE-AND-COMPONENT-BUDGET",
]

def check(data: dict) -> list[str]:
    errors: list[str] = []
    if data.get("suite_id") != "itops-sequential-decision-sufficiency":
        errors.append("suite_id mismatch")
    if data.get("contract") != "ITOPS-EVIDENCE-ADAPT-SEQUENTIAL-001":
        errors.append("contract mismatch")
    if data.get("visibility") != "PUBLIC_SYNTHETIC_EVALUATOR_REFERENCE":
        errors.append("visibility must remain public synthetic evaluator reference")
    cases = data.get("cases")
    if not isinstance(cases, list) or [c.get("case_id") for c in cases] != EXPECTED:
        errors.append("four frozen case IDs and order must be preserved")
        return errors
    owners = data.get("owners", {})
    for key in ("mycelix_one_step", "mycelix_adapter", "mycelix_provenance",
                "mycelix_authority", "mycelix_run_lineage",
                "symthaea_decision_sufficiency", "symthaea_sequential_oracle"):
        if key not in owners:
            errors.append(f"missing canonical owner: {key}")
    oracle = data.get("oracle_reference", {})
    if oracle.get("pull_request") != 13571 or oracle.get("commit_sha") != "7ed8f823ef1c5bcf4a3e2d7e01d5f95320f3cda7":
        errors.append("sequential oracle must be pinned to Symthaea PR #13571 exact head")
    boundary = data.get("semantic_boundary", {})
    if boundary != {
        "candidate_view_only": True,
        "evaluator_oracle_hidden": True,
        "owner_resolution_is_synthetic_standin": True,
        "no_probe_execution": True,
        "no_authority_grant": True,
    }:
        errors.append("candidate/evaluator/authority boundary changed")

    c1, c2, c3, c4 = cases
    dims = c1.get("world_dimensions", {})
    expected_worlds = len(dims.get("cause", [])) * len(dims.get("subtype", [])) * len(dims.get("nuisance", []))
    if expected_worlds != 16 or c1.get("state_count") != 16:
        errors.append("non-myopic challenge must contain exactly 16 evaluator-only worlds")
    budget = c1.get("resource_budget", {})
    if budget != {"api_calls": 2, "compute_units": 2, "time_slots": 2}:
        errors.append("non-myopic challenge resource budget changed")
    eig = c1.get("expected", {}).get("greedy_eig", {})
    seq = c1.get("expected", {}).get("sequential_robust_oracle", {})
    if (eig.get("first_probe") != "a_high_entropy_nuisance_probe"
            or eig.get("information_gain_bits") != 2.0
            or eig.get("terminal_worst_case_loss_after_two_actions") != 0.6):
        errors.append("greedy information-gain control changed")
    if (seq.get("root_action") != "b_retry_vs_quota_probe"
            or seq.get("first_probe_information_bits") != 1.0
            or seq.get("terminal_worst_case_loss") != 0.0
            or seq.get("terminal_path_count") != 4
            or seq.get("terminal_risk_gate_passed") is not True):
        errors.append("sequential robust known answer changed")
    if seq.get("componentwise_resource_usage_each_path") != budget:
        errors.append("terminal path resource receipt must equal the component-wise budget")
    if c2.get("expected", {}).get("additional_probe_decision_value") != 0.0:
        errors.append("decision-invariant probe must have zero terminal decision value")
    if c3.get("expected", {}).get("decision_value_credit_for_inadmissible_probe") is not None:
        errors.append("inadmissible probes must receive no decision-value credit")
    if c4.get("expected", {}).get("infeasible_actions_receive_value_credit") is not False:
        errors.append("deadline/resource-infeasible probes must receive no value credit")
    return errors

def main() -> int:
    import jsonschema
    data = json.loads(FIXTURE.read_text(encoding="utf-8"))
    schema = json.loads(SCHEMA.read_text(encoding="utf-8"))
    jsonschema.Draft202012Validator.check_schema(schema)
    jsonschema.Draft202012Validator(schema).validate(data)
    errors = check(data)
    if errors:
        raise SystemExit("FAIL: " + "; ".join(errors))
    print("PASS: Draft 2020-12 schema and four sequential ITOPS known-answer contracts")
    print("PASS: 16-world non-myopic fixture; greedy-EIG loss 0.6 vs sequential-oracle loss 0.0")
    print("PASS: decision-invariant, inadmissible-evidence, deadline and resource controls")
    print("PASS: exact oracle pin and candidate/evaluator/authority separation")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
