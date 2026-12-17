#!/usr/bin/env python3
"""Evaluate a human-judged Mycelix local-intent search run.

This evaluator is metric code only. It does not assign relevance, create qrels,
or turn unjudged documents into known negatives.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

RELATIONS = {
    "exact", "substitute", "complement", "repair_path",
    "rental_path", "service_path", "capability_path", "unrelated",
}
HARD_STATES = {"pass", "fail", "unknown", "not_applicable", "unassessed"}
LANES = {"eligible", "needs_information", "excluded", "adjacent"}


class EvaluationError(ValueError):
    """Malformed run/qrels: fail closed instead of emitting partial metrics."""


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows = []
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            value = json.loads(line)
        except json.JSONDecodeError as error:
            raise EvaluationError(f"{path}:{number}: {error}") from error
        if not isinstance(value, dict):
            raise EvaluationError(f"{path}:{number}: expected JSON object")
        rows.append(value)
    return rows


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def _dcg(grades: list[int], cutoff: int) -> float:
    return sum((2**grade - 1) / math.log2(rank + 1)
               for rank, grade in enumerate(grades[:cutoff], start=1))


def _macro(values: list[float]) -> float | None:
    return round(sum(values) / len(values), 6) if values else None


def evaluate(
    queries: list[dict[str, Any]],
    qrels_rows: list[dict[str, str]],
    run_rows: list[dict[str, str]],
    cutoff: int = 10,
    recall_cutoff: int = 50,
) -> dict[str, Any]:
    if cutoff < 1 or recall_cutoff < cutoff:
        raise EvaluationError("cutoff must be >=1 and recall_cutoff must be >= cutoff")

    query_ids = [row.get("query_id") for row in queries]
    if any(not isinstance(qid, str) or not qid for qid in query_ids):
        raise EvaluationError("query corpus has missing query_id")
    if len(query_ids) != len(set(query_ids)):
        raise EvaluationError("query corpus has duplicate query_id")
    query_set = set(query_ids)

    qrels: dict[tuple[str, str], dict[str, Any]] = {}
    qrels_by_query: dict[str, dict[str, dict[str, Any]]] = defaultdict(dict)
    for number, row in enumerate(qrels_rows, 1):
        qid, did = row.get("query_id", ""), row.get("doc_id", "")
        if qid not in query_set or not did:
            raise EvaluationError(f"qrels row {number}: unknown query or missing doc_id")
        if (qid, did) in qrels:
            raise EvaluationError(f"duplicate qrel: {qid}/{did}")
        try:
            grade = int(row.get("usefulness_grade", ""))
        except ValueError as error:
            raise EvaluationError(f"qrels row {number}: invalid usefulness_grade") from error
        if grade not in range(4):
            raise EvaluationError(f"qrels row {number}: grade must be 0..3")
        relation = row.get("relation", "")
        hard_status = row.get("hard_constraint_status", "unassessed")
        if relation not in RELATIONS:
            raise EvaluationError(f"qrels row {number}: invalid relation {relation!r}")
        if hard_status not in HARD_STATES:
            raise EvaluationError(f"qrels row {number}: invalid hard_constraint_status")
        item = {"grade": grade, "relation": relation, "hard_status": hard_status}
        qrels[(qid, did)] = item
        qrels_by_query[qid][did] = item

    systems: dict[str, dict[str, list[dict[str, Any]]]] = defaultdict(lambda: defaultdict(list))
    seen_run_docs: set[tuple[str, str, str]] = set()
    for number, row in enumerate(run_rows, 1):
        system = row.get("system", "")
        qid = row.get("query_id", "")
        did = row.get("doc_id", "")
        if not system or qid not in query_set or not did:
            raise EvaluationError(f"run row {number}: missing system/query/doc")
        key = (system, qid, did)
        if key in seen_run_docs:
            raise EvaluationError(f"duplicate run document: {key}")
        seen_run_docs.add(key)
        try:
            rank = int(row.get("rank", ""))
        except ValueError as error:
            raise EvaluationError(f"run row {number}: invalid rank") from error
        if rank < 1:
            raise EvaluationError(f"run row {number}: rank must be positive")
        relation = row.get("relation", "")
        lane = row.get("claimed_lane", "")
        hard_status = row.get("hard_status", "")
        if relation not in RELATIONS:
            raise EvaluationError(f"run row {number}: invalid relation {relation!r}")
        if lane not in LANES:
            raise EvaluationError(f"run row {number}: invalid claimed_lane {lane!r}")
        if hard_status not in HARD_STATES:
            raise EvaluationError(f"run row {number}: invalid hard_status {hard_status!r}")
        systems[system][qid].append({**row, "rank_int": rank})

    if not systems:
        raise EvaluationError("run is empty")
    reports: dict[str, Any] = {}
    for system, per_query in systems.items():
        if set(per_query) != query_set:
            missing = sorted(query_set - set(per_query))
            extra = sorted(set(per_query) - query_set)
            raise EvaluationError(f"{system}: run/query coverage mismatch missing={missing[:5]} extra={extra[:5]}")

        ndcgs: list[float] = []
        mrrs: list[float] = []
        recalls: list[float] = []
        judged = unjudged = returned = 0
        relation_confusion: Counter[str] = Counter()
        relation_compared = relation_mismatches = 0
        eligible_assessed = eligible_violations = eligible_unassessed = 0
        unknown_claimed_eligible = 0
        hard_status_compared = hard_status_mismatches = 0
        per_query_report: dict[str, Any] = {}

        for qid in query_ids:
            rows = sorted(per_query[qid], key=lambda row: row["rank_int"])
            ranks = [row["rank_int"] for row in rows]
            if len(ranks) != len(set(ranks)):
                raise EvaluationError(f"{system}/{qid}: duplicate rank")
            all_qrels = qrels_by_query.get(qid, {})
            relevant_ids = {did for did, judged_row in all_qrels.items() if judged_row["grade"] >= 2}
            if not relevant_ids:
                raise EvaluationError(f"{qid}: no judged relevant candidates (grade >= 2)")

            returned += len(rows)
            top = rows[:cutoff]
            gains: list[int] = []
            for row in top:
                judgment = all_qrels.get(row["doc_id"])
                if judgment is None:
                    gains.append(0)
                    unjudged += 1
                else:
                    gains.append(judgment["grade"])
                    judged += 1
                    expected_relation = judgment["relation"]
                    observed_relation = row["relation"]
                    relation_compared += 1
                    mismatch = expected_relation != observed_relation
                    relation_mismatches += int(mismatch)
                    relation_confusion[f"{expected_relation}->{observed_relation}"] += 1

                if judgment is not None:
                    adjudicated_hard = judgment["hard_status"]
                    if adjudicated_hard not in {"not_applicable", "unassessed"}:
                        hard_status_compared += 1
                        if row["hard_status"] != adjudicated_hard:
                            hard_status_mismatches += 1

                if row["claimed_lane"] == "eligible":
                    system_hard = row["hard_status"]
                    adjudicated_hard = judgment["hard_status"] if judgment is not None else "unassessed"
                    if (
                        judgment is None
                        or adjudicated_hard in {"unassessed", "not_applicable"}
                        or system_hard in {"unassessed", "not_applicable"}
                    ):
                        eligible_unassessed += 1
                    else:
                        eligible_assessed += 1
                        if adjudicated_hard in {"fail", "unknown"} or system_hard in {"fail", "unknown"}:
                            eligible_violations += 1
                        if adjudicated_hard == "unknown" or system_hard == "unknown":
                            unknown_claimed_eligible += 1

            ideal_grades = sorted(
                (item["grade"] for item in all_qrels.values()), reverse=True
            )[:cutoff]
            ideal_dcg = _dcg(ideal_grades, cutoff)
            ndcg = _dcg(gains, cutoff) / ideal_dcg if ideal_dcg else 0.0
            ndcgs.append(ndcg)

            first_relevant_rank = next(
                (row["rank_int"] for row in rows
                 if row["doc_id"] in relevant_ids),
                None,
            )
            mrrs.append(1.0 / first_relevant_rank if first_relevant_rank else 0.0)
            retrieved_relevant = {
                row["doc_id"] for row in rows[:recall_cutoff]
                if row["doc_id"] in relevant_ids
            }
            recalls.append(len(retrieved_relevant) / len(relevant_ids))

            per_query_report[qid] = {
                f"nDCG@{cutoff}": round(ndcg, 6),
                "MRR": round(mrrs[-1], 6),
                f"Recall@{recall_cutoff}": round(recalls[-1], 6),
                "judged_returned": sum(1 for row in top if row["doc_id"] in all_qrels),
                "unjudged_returned": sum(1 for row in top if row["doc_id"] not in all_qrels),
            }

        reports[system] = {
            "query_count": len(query_ids),
            f"mean_nDCG@{cutoff}": _macro(ndcgs),
            "mean_MRR": _macro(mrrs),
            f"mean_Recall@{recall_cutoff}": _macro(recalls),
            "judged_returned": judged,
            "unjudged_returned": unjudged,
            "unjudged_return_rate": round(unjudged / (judged + unjudged), 6) if judged + unjudged else None,
            "relation_mismatch_rate": round(relation_mismatches / relation_compared, 6) if relation_compared else None,
            "relation_confusion": dict(sorted(relation_confusion.items())),
            "eligible_assessed": eligible_assessed,
            "eligible_hard_constraint_violations": eligible_violations,
            "eligible_hard_constraint_violation_rate": round(eligible_violations / eligible_assessed, 6) if eligible_assessed else None,
            "unknown_claimed_eligible": unknown_claimed_eligible,
            "eligible_unassessed": eligible_unassessed,
            "hard_status_compared": hard_status_compared,
            "hard_status_mismatches": hard_status_mismatches,
            "hard_status_mismatch_rate": round(hard_status_mismatches / hard_status_compared, 6) if hard_status_compared else None,
            "per_query": per_query_report,
        }

    return {
        "benchmark": "mycelix-local-intent",
        "nDCG_gain": "2^grade - 1; grades 0..3",
        "cutoff": cutoff,
        "recall_cutoff": recall_cutoff,
        "queries": len(query_ids),
        "systems": reports,
        "notes": [
            "Synthetic smoke fixtures are not a relevance-quality result.",
            "Unjudged results add zero nDCG gain and are reported separately; they are not assumed relevant or irrelevant.",
            "Eligibility violations are adjudicated against the human qrels hard status, not the system-reported status. A candidate claimed eligible with adjudicated fail or unknown counts as a violation.",
            "Eligible results with unassessed hard status are reported separately and excluded from the assessed violation denominator.",
            "Relation type and usefulness grade are independent labels.",
            "Macro ranking metrics are per-query averages; no aggregate score replaces per-relation/per-query analysis.",
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--queries", type=Path, required=True)
    parser.add_argument("--qrels", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--k", type=int, default=10)
    parser.add_argument("--recall-k", type=int, default=50)
    args = parser.parse_args()
    try:
        result = evaluate(
            read_jsonl(args.queries), read_csv(args.qrels), read_csv(args.run),
            cutoff=args.k, recall_cutoff=args.recall_k,
        )
    except (OSError, EvaluationError) as error:
        parser.error(str(error))
    encoded = json.dumps(result, indent=2, sort_keys=True)
    if args.output:
        args.output.write_text(encoded + "
", encoding="utf-8")
    print(encoded)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
