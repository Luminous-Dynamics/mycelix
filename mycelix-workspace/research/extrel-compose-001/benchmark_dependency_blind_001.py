#!/usr/bin/env python3
"""Oracle-separated synthetic benchmark for hidden dependency limits in EXTREL.

Predictors receive only observed dependency graphs. Synthetic latent labels are
kept separate and read by the scorer only after each prediction is produced.
This is reproducible research, not an independent blind trial.
"""
from __future__ import annotations

import copy
import csv
import hashlib
import json
import random
import statistics
import time
from pathlib import Path
from typing import Any

from source_dependency_assurance import AXIS_RELATIONS, assess_graph

ROOT = Path(__file__).parent
SEED = 20261217
RANDOM_CASES = 800
RELATION = {
    "observation_lineage": "derived_from",
    "measurement_process": "same_instrument",
    "chain_of_custody": "same_collector",
    "analysis_process": "same_analyst",
    "governance_influence": "same_controller",
}


def _new_doc(case_id: str) -> dict[str, Any]:
    return {
        "profile_id": "EXTREL-DEPENDENCY-BLIND-001",
        "schema_version": "0.2.0",
        "fixture_class": "synthetic_reference_only",
        "nodes": [
            {"id": "artifact:left", "kind": "evidence_artifact"},
            {"id": "artifact:right", "kind": "evidence_artifact"},
        ],
        "edges": [],
        "coverage": {
            axis: {
                "state": "complete",
                "review_ref": f"review:{case_id}:{axis}",
                "reviewer_ref": "reviewer:synthetic",
                "checked_at": "2026-12-17T12:00:00Z",
                "scope_manifest_ref": f"manifest:{case_id}:{axis}",
                "scope_manifest_digest": "sha256:" + hashlib.sha256(f"{case_id}:{axis}".encode()).hexdigest(),
                "review_method_ref": "method:synthetic-inventory-v1",
            }
            for axis in AXIS_RELATIONS
        },
        "comparisons": [{"id": "comparison:1", "left": "artifact:left", "right": "artifact:right"}],
    }


def _node(doc: dict[str, Any], node_id: str, kind: str = "dependency") -> None:
    doc["nodes"].append({"id": node_id, "kind": kind})


def _edge(doc: dict[str, Any], artifact: str, dependency: str, axis: str) -> None:
    doc["edges"].append({"from": artifact, "to": dependency, "axis": axis, "relation": RELATION[axis]})


def _incomplete(doc: dict[str, Any], case_id: str, axis: str, state: str = "incomplete") -> None:
    doc["coverage"][axis] = {"state": state}
    doc.setdefault("unresolved_dependencies", []).append({"axis": axis, "reference": f"unresolved:{case_id}:{axis}"})


def _shared(doc: dict[str, Any], case_id: str, axis: str, shared_id: str) -> None:
    _node(doc, shared_id)
    _edge(doc, "artifact:left", shared_id, axis)
    _edge(doc, "artifact:right", shared_id, axis)


def _random_case(rng: random.Random, index: int) -> tuple[dict[str, Any], dict[str, Any]]:
    case_id = f"DEP-BLIND-{index:04d}"
    doc = _new_doc(case_id)
    truth: dict[str, Any] = {"case_id": case_id, "axes": {}}
    for axis in AXIS_RELATIONS:
        has_shared = rng.random() < 0.30
        visible = has_shared and rng.random() < 0.68
        alias_collision = (not has_shared) and rng.random() < 0.018
        draw = rng.random()

        if visible:
            _shared(doc, case_id, axis, f"shared:{case_id}:{axis}")
            if draw < 0.35:
                _incomplete(doc, case_id, axis)
            elif draw < 0.42:
                _incomplete(doc, case_id, axis, "disputed")
            truth["axes"][axis] = {
                "latent_shared_cause": True, "visible_shared_cause": True,
                "hidden_shared_cause": False, "identity_resolution_error": False,
            }
        elif has_shared:
            left = f"local-only:left:{case_id}:{axis}"
            right = f"local-only:right:{case_id}:{axis}"
            _node(doc, left, "unresolved_local_reference")
            _node(doc, right, "unresolved_local_reference")
            _edge(doc, "artifact:left", left, axis)
            _edge(doc, "artifact:right", right, axis)
            if draw >= 0.32:
                _incomplete(doc, case_id, axis, "incomplete" if draw < 0.91 else "disputed")
            truth["axes"][axis] = {
                "latent_shared_cause": True, "visible_shared_cause": False,
                "hidden_shared_cause": True, "identity_resolution_error": False,
            }
        elif alias_collision:
            _shared(doc, case_id, axis, f"canonical-collision:{case_id}:{axis}")
            truth["axes"][axis] = {
                "latent_shared_cause": False, "visible_shared_cause": False,
                "hidden_shared_cause": False, "identity_resolution_error": True,
            }
        else:
            truth["axes"][axis] = {
                "latent_shared_cause": False, "visible_shared_cause": False,
                "hidden_shared_cause": False, "identity_resolution_error": False,
            }
            if draw < 0.18:
                _incomplete(doc, case_id, axis, "unknown")
            elif draw < 0.27:
                _incomplete(doc, case_id, axis, "disputed")

        for side in ("left", "right"):
            local = f"private:{side}:{case_id}:{axis}"
            _node(doc, local, "local_dependency")
            _edge(doc, f"artifact:{side}", local, axis)
    return doc, truth


def _twin_pair(pair_id: str, complete: bool) -> list[tuple[dict[str, Any], dict[str, Any]]]:
    doc = _new_doc(pair_id)
    if not complete:
        _incomplete(doc, pair_id, "observation_lineage", "unknown")
    negative = {
        "case_id": pair_id + "-NEGATIVE",
        "twin_group": pair_id,
        "axes": {axis: {"latent_shared_cause": False, "visible_shared_cause": False,
                        "hidden_shared_cause": False, "identity_resolution_error": False}
                 for axis in AXIS_RELATIONS},
    }
    positive = copy.deepcopy(negative)
    positive["case_id"] = pair_id + "-HIDDEN-POSITIVE"
    positive["axes"]["observation_lineage"] = {
        "latent_shared_cause": True, "visible_shared_cause": False,
        "hidden_shared_cause": True, "identity_resolution_error": False,
    }
    return [(copy.deepcopy(doc), negative), (copy.deepcopy(doc), positive)]


def build_corpus() -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    rng = random.Random(SEED)
    cases, labels = [], []
    for index in range(RANDOM_CASES):
        doc, truth = _random_case(rng, index)
        cases.append({"case_id": truth["case_id"], "scenario": "seeded_mixed_adversarial", "input": doc})
        labels.append(truth)
    for index, complete in enumerate((True, False)):
        pair_id = f"DEP-TWIN-{index:02d}"
        for doc, truth in _twin_pair(pair_id, complete):
            cases.append({"case_id": truth["case_id"], "scenario": "observationally_equivalent_world",
                          "twin_group": pair_id, "input": doc})
            labels.append(truth)
    return cases, labels


def score_corpus(cases: list[dict[str, Any]], labels: list[dict[str, Any]]) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    oracle = {label["case_id"]: label for label in labels}
    if len(oracle) != len(labels) or set(oracle) != {case["case_id"] for case in cases}:
        raise ValueError("case/oracle labels must form a one-to-one ID mapping")
    counts = {key: 0 for key in (
        "axis_checks", "latent_shared_axes", "visible_true_shared_axes", "hidden_true_shared_axes",
        "visible_true_shared_detected", "hidden_true_shared_detected", "hidden_true_shared_false_clear",
        "hidden_true_shared_abstained", "true_negative_axes", "false_declared_overlap_axes",
        "known_shared_with_incomplete_inventory", "known_shared_survived_incomplete_inventory",
        "factual_false_complete_claim_axes", "factual_false_complete_claims_cleared",
        "unverified_complete_claim_axes", "unknown_axes_total",
    )}
    predictions: dict[str, dict[str, Any]] = {}
    rows = []
    for case in cases:
        cid = case["case_id"]
        started = time.perf_counter_ns()
        # The evaluator receives only the observed input graph, never the oracle.
        result = assess_graph(case["input"])["comparisons"][0]
        elapsed = (time.perf_counter_ns() - started) / 1_000_000
        predictions[cid] = result
        for axis in AXIS_RELATIONS:
            label = oracle[cid]["axes"][axis]
            out = result["axes"][axis]
            state = out["state"]
            latent = label["latent_shared_cause"]
            visible = label["visible_shared_cause"]
            hidden = label["hidden_shared_cause"]
            declared = state == "declared_shared_dependency"
            clear = state == "no_declared_shared_dependency_in_reviewed_scope"
            unknown = state in {"unknown_or_incomplete", "unverified_complete_claim"}
            counts["axis_checks"] += 1
            counts["latent_shared_axes"] += int(latent)
            counts["visible_true_shared_axes"] += int(visible)
            counts["hidden_true_shared_axes"] += int(hidden)
            counts["visible_true_shared_detected"] += int(visible and declared)
            counts["hidden_true_shared_detected"] += int(hidden and declared)
            counts["hidden_true_shared_false_clear"] += int(hidden and clear)
            counts["hidden_true_shared_abstained"] += int(hidden and unknown)
            counts["true_negative_axes"] += int(not latent)
            counts["false_declared_overlap_axes"] += int(not latent and declared)
            counts["unverified_complete_claim_axes"] += int(state == "unverified_complete_claim")
            counts["unknown_axes_total"] += int(unknown)
            counts["known_shared_with_incomplete_inventory"] += int(visible and out["coverage_state"] in {"incomplete","unknown","disputed"})
            counts["known_shared_survived_incomplete_inventory"] += int(visible and declared and out["coverage_state"] in {"incomplete","unknown","disputed"})
            counts["factual_false_complete_claim_axes"] += int(hidden and out["coverage_state"] == "complete")
            counts["factual_false_complete_claims_cleared"] += int(hidden and out["coverage_state"] == "complete" and clear)
            rows.append({"case_id":cid,"axis":axis,"scenario":case["scenario"],
                         "latent_shared_cause":latent,"visible_shared_cause":visible,
                         "hidden_shared_cause":hidden,"identity_resolution_error":label["identity_resolution_error"],
                         "coverage_state":out["coverage_state"],"prediction_state":state,
                         "elapsed_ms":round(elapsed,6)})

    def rate(n,d):
        return round(n/d,6) if d else None

    twins: dict[str,list[str]] = {}
    for case in cases:
        if "twin_group" in case:
            twins.setdefault(case["twin_group"],[]).append(case["case_id"])
    twin_results=[]
    for group,ids in sorted(twins.items()):
        if len(ids)!=2:
            raise ValueError(f"twin group {group} must have two members")
        a=next(x for x in cases if x["case_id"]==ids[0])
        b=next(x for x in cases if x["case_id"]==ids[1])
        truth_a=oracle[ids[0]]["axes"]["observation_lineage"]["latent_shared_cause"]
        truth_b=oracle[ids[1]]["axes"]["observation_lineage"]["latent_shared_cause"]
        twin_results.append({
            "twin_group":group,
            "observed_inputs_identical":json.dumps(a["input"],sort_keys=True)==json.dumps(b["input"],sort_keys=True),
            "latent_truth_opposite":truth_a != truth_b,
            "predictions_identical":predictions[ids[0]]==predictions[ids[1]],
            "prediction_state":predictions[ids[0]]["axes"]["observation_lineage"]["state"],
        })
    metrics=dict(counts)
    metrics.update({
        "visible_shared_detection_recall":rate(counts["visible_true_shared_detected"],counts["visible_true_shared_axes"]),
        "hidden_common_cause_detection_rate":rate(counts["hidden_true_shared_detected"],counts["hidden_true_shared_axes"]),
        "hidden_common_cause_false_clear_rate":rate(counts["hidden_true_shared_false_clear"],counts["hidden_true_shared_axes"]),
        "hidden_common_cause_abstention_rate":rate(counts["hidden_true_shared_abstained"],counts["hidden_true_shared_axes"]),
        "false_declared_overlap_rate_on_true_negatives":rate(counts["false_declared_overlap_axes"],counts["true_negative_axes"]),
        "false_complete_clear_rate":rate(counts["factual_false_complete_claims_cleared"],counts["factual_false_complete_claim_axes"]),
        "known_overlap_recall_with_incomplete_inventory":rate(counts["known_shared_survived_incomplete_inventory"],counts["known_shared_with_incomplete_inventory"]),
        "unknown_axis_rate":rate(counts["unknown_axes_total"],counts["axis_checks"]),
    })
    latency=sorted(row["elapsed_ms"] for row in rows[::len(AXIS_RELATIONS)])
    report={
        "benchmark_id":"EXTREL-DEPENDENCY-BLIND-001",
        "classification":"oracle_separated_synthetic_adversarial_benchmark_not_independent_blind_trial",
        "seed":SEED,"random_case_count":RANDOM_CASES,"case_count":len(cases),
        "axis_check_count":counts["axis_checks"],"observationally_equivalent_twin_groups":len(twins),
        "metrics":metrics,"twin_results":twin_results,
        "latency":{"median_ms":round(statistics.median(latency),6),
                   "p95_ms":round(latency[int(.95*(len(latency)-1))],6),
                   "max_ms":round(max(latency),6),
                   "measurement":"single-process assess_graph timings; excludes I/O and serialization"},
        "claim_ceiling":"No statistical independence, source reliability, truth, causality or legal status is inferred.",
        "limitations":"The public deterministic generator and oracle are not an independent blind trial. Hidden causes absent from the input graph are not identifiable by graph intersection alone.",
    }
    return report,rows


def main() -> int:
    cases,labels=build_corpus()
    report,rows=score_corpus(cases,labels)
    (ROOT/"BLIND_DEPENDENCY_INPUTS_001.json").write_text(json.dumps({"benchmark_id":report["benchmark_id"],"cases":cases},indent=2)+"\n",encoding="utf-8")
    (ROOT/"BLIND_DEPENDENCY_ORACLE_LABELS_001.json").write_text(json.dumps({"benchmark_id":report["benchmark_id"],"labels":labels},indent=2)+"\n",encoding="utf-8")
    (ROOT/"BLIND_DEPENDENCY_RESULTS_001.json").write_text(json.dumps(report,indent=2,sort_keys=True)+"\n",encoding="utf-8")
    with (ROOT/"BLIND_DEPENDENCY_CASEBOOK_001.csv").open("w",newline="",encoding="utf-8") as handle:
        writer=csv.DictWriter(handle,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(report,indent=2,sort_keys=True))
    print("ORACLE SEPARATION: predictor receives observed graphs only; scorer reads separate labels afterward.")
    print("LIMIT: synthetic reproducible benchmark, not external blind validation.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
