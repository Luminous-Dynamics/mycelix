#!/usr/bin/env python3
"""M9 sensor-coverage applicability adapter: structural join only, no authority."""
from __future__ import annotations
import copy
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OWNERS = {
    "applicability": "#1087", "currentness": "#2631", "evidence_lease": "#181",
    "provenance": "#6140", "history": "#6214", "finality": "#6136",
    "change_impact": "#6219",
}

def evaluate(bundle):
    owner = bundle.get("owner_results", {})
    if set(owner) != set(OWNERS):
        return {"binding_status": "INCOMPLETE"}
    for key, expected in OWNERS.items():
        if owner[key].get("owner_issue") != expected:
            return {"binding_status": "OWNER_REFERENCE_MISMATCH"}
    claim_keys = ("applicability", "currentness", "provenance", "history", "finality", "change_impact")
    if any(owner[k].get("claim_id") != bundle.get("claim_id") for k in claim_keys):
        return {"binding_status": "CLAIM_BINDING_MISMATCH"}
    subject_keys = {
        "applicability": "target_subject_digest", "currentness": "subject_digest",
        "provenance": "subject_digest", "history": "subject_digest",
        "finality": "subject_digest", "change_impact": "subject_digest",
    }
    if any(owner[k].get(v) != bundle.get("subject_digest") for k, v in subject_keys.items()):
        return {"binding_status": "SUBJECT_BINDING_MISMATCH"}
    scope_keys = ("applicability", "currentness", "provenance", "history", "finality", "change_impact")
    if any(owner[k].get("scope_digest") != bundle.get("scope_digest") for k in scope_keys):
        return {"binding_status": "SCOPE_BINDING_MISMATCH"}
    frontier_keys = ("currentness", "provenance", "history", "finality", "change_impact")
    if any(owner[k].get("frontier_digest") != bundle.get("frontier_digest") for k in frontier_keys):
        return {"binding_status": "FRONTIER_BINDING_MISMATCH"}
    if (owner["history"].get("operation_digest") != bundle.get("operation_digest")
            or owner["finality"].get("operation_digest") != bundle.get("operation_digest")):
        return {"binding_status": "OPERATION_BINDING_MISMATCH"}
    actions = bundle.get("expected_action_ids")
    if (not isinstance(actions, list) or not actions or actions != sorted(actions)
            or len(set(actions)) != len(actions)
            or any(owner[k].get("expected_action_ids") != actions for k in ("provenance", "history", "finality"))):
        return {"binding_status": "ACTION_DENOMINATOR_MISMATCH"}
    h = owner["evidence_lease"]
    verified, expiry, cap = h.get("verified_at_ms"), h.get("valid_until_ms"), h.get("consumer_cap_ms")
    if any(type(x) is not int or x < 0 for x in (verified, expiry, cap)):
        return {"binding_status": "INVALID_HORIZON_INTERVAL"}
    if expiry < verified or cap < verified:
        return {"binding_status": "INVALID_HORIZON_INTERVAL"}
    if cap > expiry:
        return {"binding_status": "HORIZON_WIDENED"}
    impact = owner["change_impact"]
    affected, unaffected = impact.get("affected_dimensions", []), impact.get("unaffected_dimensions", [])
    if set(affected) & set(unaffected):
        return {"binding_status": "INVALID_OWNER_IMPACT_OUTPUT"}
    if impact.get("change_coverage") != "COMPLETE" and unaffected:
        return {"binding_status": "INVALID_OWNER_IMPACT_OUTPUT"}
    return {
        "binding_status": "BOUND", "horizon_status": "CAP_NON_WIDENED",
        "applicability": owner["applicability"]["status"],
        "currentness": owner["currentness"]["status"],
        "source_relationship": owner["provenance"]["source_relationship"],
        "observation_coverage": owner["provenance"]["coverage_status"],
        "operation_history": owner["history"]["completeness"],
        "effect_finality": owner["finality"]["status"],
        "change_coverage": impact["change_coverage"],
        "change_disposition": impact["disposition"],
        "effect_boundary_instruction": "RECHECK_OWNER_FINALITY",
    }

def diff_paths(left, right, prefix=""):
    if isinstance(left, dict) and isinstance(right, dict):
        out = []
        for key in sorted(set(left) | set(right)):
            if key not in left or key not in right:
                out.append(f"{prefix}.{key}" if prefix else key)
            else:
                out.extend(diff_paths(left[key], right[key], f"{prefix}.{key}" if prefix else key))
        return out
    if isinstance(left, list) and isinstance(right, list):
        if len(left) != len(right):
            return [prefix]
        out = []
        for i, (a, b) in enumerate(zip(left, right)):
            out.extend(diff_paths(a, b, f"{prefix}[{i}]"))
        return out
    return [] if left == right else [prefix]

def main():
    doc = json.loads((ROOT / "scenarios.v0.1.json").read_text())
    oracle = json.loads((ROOT / "oracle.v0.1.json").read_text())
    json.loads((ROOT / "corpus.schema.v0.1.json").read_text())
    json.loads((ROOT / "scenario.schema.v0.1.json").read_text())
    json.loads((ROOT / "oracle.schema.v0.1.json").read_text())
    cases, outcomes = doc["scenarios"], oracle["outcomes"]
    expected = {row["scenario_id"]: row["expected"] for row in outcomes}
    assert doc["scenario_count"] == len(cases) == 20
    assert oracle["outcome_count"] == len(expected) == 20
    assert len({c["scenario_id"] for c in cases}) == 20
    assert set(expected) == {c["scenario_id"] for c in cases}
    for case in cases:
        got = evaluate(case["bundle"])
        assert got == expected[case["scenario_id"]], (case["scenario_id"], got, expected[case["scenario_id"]])
        assert got.get("effect_boundary_instruction") != "PERMIT"
    by_id = {c["scenario_id"]: c for c in cases}
    pairs = oracle["pairs"]
    assert len(pairs) == 10
    for pair in pairs:
        a, b = by_id[pair["control_scenario_id"]], by_id[pair["challenge_scenario_id"]]
        left = {k:v for k,v in a.items() if k not in ("scenario_id","variant")}
        right = {k:v for k,v in b.items() if k not in ("scenario_id","variant")}
        assert diff_paths(left, right) == [pair["changed_path"]], pair["pair_id"]
    pristine = copy.deepcopy(cases[0]["bundle"])
    mutations = []
    m=copy.deepcopy(pristine);del m["owner_results"]["history"];mutations.append((m,"INCOMPLETE"))
    m=copy.deepcopy(pristine);m["owner_results"]["provenance"]["scope_digest"]="sha256:"+"e"*64;mutations.append((m,"SCOPE_BINDING_MISMATCH"))
    m=copy.deepcopy(pristine);m["owner_results"]["currentness"]["frontier_digest"]="sha256:"+"e"*64;mutations.append((m,"FRONTIER_BINDING_MISMATCH"))
    m=copy.deepcopy(pristine);m["owner_results"]["finality"]["operation_digest"]="sha256:"+"e"*64;mutations.append((m,"OPERATION_BINDING_MISMATCH"))
    m=copy.deepcopy(pristine);m["owner_results"]["history"]["expected_action_ids"]=["action-001"];mutations.append((m,"ACTION_DENOMINATOR_MISMATCH"))
    m=copy.deepcopy(pristine);m["owner_results"]["evidence_lease"]["consumer_cap_ms"]+=1;mutations.append((m,"HORIZON_WIDENED"))
    m=copy.deepcopy(pristine);m["owner_results"]["evidence_lease"]["valid_until_ms"]=999;mutations.append((m,"INVALID_HORIZON_INTERVAL"))
    m=copy.deepcopy(pristine);m["owner_results"]["change_impact"]["affected_dimensions"]=["measurement"];m["owner_results"]["change_impact"]["unaffected_dimensions"]=["measurement"];mutations.append((m,"INVALID_OWNER_IMPACT_OUTPUT"))
    m=copy.deepcopy(pristine);m["owner_results"]["change_impact"]["change_coverage"]="UNKNOWN";m["owner_results"]["change_impact"]["unaffected_dimensions"]=["measurement"];mutations.append((m,"INVALID_OWNER_IMPACT_OUTPUT"))
    m=copy.deepcopy(pristine);m["owner_results"]["applicability"]["owner_issue"]="#9999";mutations.append((m,"OWNER_REFERENCE_MISMATCH"))
    for bundle,status in mutations:
        assert evaluate(bundle).get("binding_status")==status
    print(f"M9-SCA: 20/20 owner-binding oracle matches; 10/10 strict pairs; {len(mutations)}/{len(mutations)} adversarial join mutations rejected.")

if __name__ == "__main__":
    main()
