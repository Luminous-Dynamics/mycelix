#!/usr/bin/env python3
"""Strict, dependency-free evaluator for the published MIPR retrieval format.

Metric values are reported on the dataset card's 0..100 scale.
Unjudged retrieved products receive zero gain for nDCG, but are separately
reported through judged coverage. Unknown corpus IDs and malformed runs fail.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

GAINS = {"L1": 2.0, "L2": 1.0, "N1": 0.0, "N2": 0.0, "N3": 0.0}
VALID_GRADES = set(GAINS)


class EvaluationError(ValueError):
    """Invalid benchmark input; evaluation must not silently continue."""


def load_jsonl(path: str | Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with Path(path).open("r", encoding="utf-8") as handle:
        for line_no, line in enumerate(handle, 1):
            if not line.strip():
                continue
            try:
                value = json.loads(line)
            except json.JSONDecodeError as exc:
                raise EvaluationError(f"{path}:{line_no}: invalid JSON: {exc}") from exc
            if not isinstance(value, dict):
                raise EvaluationError(f"{path}:{line_no}: expected JSON object")
            rows.append(value)
    return rows


def load_run(path: str | Path) -> list[dict[str, Any]]:
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise EvaluationError(f"cannot read run JSON {path}: {exc}") from exc
    if not isinstance(value, list) or not all(isinstance(row, dict) for row in value):
        raise EvaluationError("run must be a JSON array of {qid, ranked} objects")
    return value


def _required_string(row: dict[str, Any], key: str, context: str) -> str:
    value = row.get(key)
    if not isinstance(value, str) or not value.strip():
        raise EvaluationError(f"{context}: {key} must be a non-empty string")
    return value


def leaf_category(category_path: str) -> str:
    """MIPR's treecate_full_path uses hyphen-separated category paths."""
    leaf = category_path.rsplit("-", 1)[-1].strip()
    if not leaf:
        raise EvaluationError(f"empty leaf category in {category_path!r}")
    return leaf


def _mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def _percent(value: float) -> float:
    return round(value * 100.0, 4)


def validate_inputs(
    queries: list[dict[str, Any]],
    corpus: list[dict[str, Any]],
    qrels: list[dict[str, Any]],
    run: list[dict[str, Any]],
) -> tuple[list[str], dict[str, dict[str, str]], dict[str, str], dict[str, list[str]]]:
    query_ids = [_required_string(row, "idx", f"query row {i}") for i, row in enumerate(queries)]
    if len(query_ids) != len(set(query_ids)):
        raise EvaluationError("queries contain duplicate idx values")

    corpus_categories: dict[str, str] = {}
    for i, row in enumerate(corpus):
        item_id = _required_string(row, "item_id", f"corpus row {i}")
        if item_id in corpus_categories:
            raise EvaluationError(f"corpus contains duplicate item_id {item_id!r}")
        category = _required_string(row, "treecate_full_path", f"corpus item {item_id}")
        corpus_categories[item_id] = leaf_category(category)

    judgments: dict[str, dict[str, str]] = {}
    for i, row in enumerate(qrels):
        qid = _required_string(row, "idx", f"qrels row {i}")
        if qid in judgments:
            raise EvaluationError(f"qrels contain duplicate query idx {qid!r}")
        items = row.get("items")
        if not isinstance(items, list):
            raise EvaluationError(f"qrels query {qid}: items must be an array")
        per_query: dict[str, str] = {}
        for j, item in enumerate(items):
            if not isinstance(item, dict):
                raise EvaluationError(f"qrels query {qid}: item {j} must be an object")
            item_id = _required_string(item, "item_id", f"qrels query {qid} item {j}")
            grade = _required_string(item, "final_grade", f"qrels query {qid} item {j}")
            if grade not in VALID_GRADES:
                raise EvaluationError(f"qrels query {qid}: unsupported grade {grade!r}")
            if item_id not in corpus_categories:
                raise EvaluationError(f"qrels query {qid}: item {item_id!r} is absent from corpus")
            if item_id in per_query:
                raise EvaluationError(f"qrels query {qid}: duplicate item_id {item_id!r}")
            per_query[item_id] = grade
        judgments[qid] = per_query

    if set(judgments) != set(query_ids):
        missing = sorted(set(query_ids) - set(judgments))
        extra = sorted(set(judgments) - set(query_ids))
        raise EvaluationError(f"qrels/query coverage mismatch; missing={missing[:5]}, extra={extra[:5]}")

    ranked_by_query: dict[str, list[str]] = {}
    for i, row in enumerate(run):
        qid = _required_string(row, "qid", f"run row {i}")
        if qid in ranked_by_query:
            raise EvaluationError(f"run contains duplicate qid {qid!r}")
        ranked = row.get("ranked")
        if not isinstance(ranked, list):
            raise EvaluationError(f"run query {qid}: ranked must be an array")
        # Validate score-field coverage before examining score order. Checking
        # only after the first score would incorrectly accept an unscored prefix.
        score_presence = [
            "score" in result for result in ranked if isinstance(result, dict)
        ]
        if score_presence and any(score_presence) and not all(score_presence):
            raise EvaluationError(
                f"run query {qid}: scores must be present on every result or none"
            )
        ids: list[str] = []
        previous_score: float | None = None
        saw_score = False
        for rank, result in enumerate(ranked, 1):
            if not isinstance(result, dict):
                raise EvaluationError(f"run query {qid} rank {rank}: expected object")
            did = _required_string(result, "did", f"run query {qid} rank {rank}")
            if did not in corpus_categories:
                raise EvaluationError(f"run query {qid}: unknown corpus item_id {did!r}")
            if did in ids:
                raise EvaluationError(f"run query {qid}: duplicate result {did!r}")
            ids.append(did)
            if "score" in result:
                score = result["score"]
                if isinstance(score, bool) or not isinstance(score, (int, float)) or not math.isfinite(score):
                    raise EvaluationError(f"run query {qid} rank {rank}: score must be finite numeric")
                saw_score = True
                if previous_score is not None and score > previous_score:
                    raise EvaluationError(f"run query {qid}: ranked order is not descending by score")
                previous_score = float(score)
            elif saw_score:
                raise EvaluationError(f"run query {qid}: scores must be present on every result or none")
        ranked_by_query[qid] = ids

    if set(ranked_by_query) != set(query_ids):
        missing = sorted(set(query_ids) - set(ranked_by_query))
        extra = sorted(set(ranked_by_query) - set(query_ids))
        raise EvaluationError(f"run/query coverage mismatch; missing={missing[:5]}, extra={extra[:5]}")

    return query_ids, judgments, corpus_categories, ranked_by_query


def evaluate(
    queries: list[dict[str, Any]],
    corpus: list[dict[str, Any]],
    qrels: list[dict[str, Any]],
    run: list[dict[str, Any]],
    k: int = 10,
) -> dict[str, Any]:
    if k < 1:
        raise EvaluationError("k must be >= 1")
    query_ids, judgments, categories, ranked = validate_inputs(queries, corpus, qrels, run)

    ndcg_values: list[float] = []
    recall_l1: list[float] = []
    hit_l1_at_1: list[float] = []
    hit_l1_at_k: list[float] = []
    solution_category_recall: list[float] = []
    multi_solution_category_recall: list[float] = []
    n1_result_count = 0
    judged_result_count = 0
    eligible_result_count = 0
    unjudged_result_count = 0
    returned_result_count = 0

    for qid in query_ids:
        qrel = judgments[qid]
        results = ranked[qid][:k]
        returned_result_count += len(results)
        l1_ids = {item for item, grade in qrel.items() if grade == "L1"}
        l1_categories = {categories[item] for item in l1_ids}
        if not l1_ids:
            raise EvaluationError(f"query {qid}: no L1 judgments; MIPR task query is not evaluable")

        gains = [GAINS[qrel.get(item, "N3")] for item in results]
        dcg = sum(gain / math.log2(rank + 1) for rank, gain in enumerate(gains, 1))
        ideal_gains = sorted((GAINS[g] for g in qrel.values()), reverse=True)[:k]
        idcg = sum(gain / math.log2(rank + 1) for rank, gain in enumerate(ideal_gains, 1))
        ndcg_values.append(dcg / idcg if idcg else 0.0)

        retrieved_l1 = [item for item in results if qrel.get(item) == "L1"]
        recall_l1.append(len(set(retrieved_l1)) / len(l1_ids))
        hit_l1_at_1.append(1.0 if results and qrel.get(results[0]) == "L1" else 0.0)
        hit_l1_at_k.append(1.0 if retrieved_l1 else 0.0)

        retrieved_l1_categories = {categories[item] for item in retrieved_l1}
        category_recall = (
            len(retrieved_l1_categories) / len(l1_categories) if l1_categories else 0.0
        )
        solution_category_recall.append(category_recall)
        if len(l1_categories) >= 2:
            multi_solution_category_recall.append(category_recall)

        judged = [item for item in results if item in qrel]
        n1_count = sum(1 for item in judged if qrel[item] == "N1")
        n1_result_count += n1_count
        judged_result_count += len(judged)
        eligible_result_count += len(judged)
        unjudged_result_count += len(results) - len(judged)

    return {
        "benchmark": "MIPR",
        "metric_scale": "0-100",
        "k": k,
        "query_count": len(query_ids),
        "corpus_count": len(corpus_categories),
        "judged_pair_count": sum(len(row) for row in judgments.values()),
        "nDCG@k": _percent(_mean(ndcg_values)),
        "R-L1@k": _percent(_mean(recall_l1)),
        "Hit-L1@1": _percent(_mean(hit_l1_at_1)),
        "Hit-L1@k": _percent(_mean(hit_l1_at_k)),
        "SC-R-L1@k": _percent(_mean(solution_category_recall)),
        "SC-R-L1@k_multi_solution": _percent(_mean(multi_solution_category_recall)),
        "N1_fraction_of_judged_results@k": _percent(
            n1_result_count / judged_result_count if judged_result_count else 0.0
        ),
        "judged_coverage@k": _percent(
            judged_result_count / returned_result_count if returned_result_count else 0.0
        ),
        "returned_results@k": returned_result_count,
        "judged_returned_results@k": eligible_result_count,
        "unjudged_returned_results@k": unjudged_result_count,
        "unjudged_return_rate@k": _percent(
            unjudged_result_count / returned_result_count if returned_result_count else 0.0
        ),
        "notes": [
            "Official MIPR gains: L1=2, L2=1; N1/N2/N3=0.",
            "Unjudged products receive zero gain for nDCG and are reported separately.",
            "SC-R-L1 uses the leaf of treecate_full_path and is also reported for queries with >=2 L1 categories.",
            "N1 fraction and judged coverage are supplemental diagnostics, not official headline metrics.",
            "This evaluator does not perform inference, reranking, or candidate generation.",
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--queries", required=True, help="MIPR queries JSONL")
    parser.add_argument("--corpus", required=True, help="MIPR corpus JSONL")
    parser.add_argument("--qrels", required=True, help="MIPR qrels JSONL")
    parser.add_argument("--run", required=True, help="run JSON array")
    parser.add_argument("--k", type=int, default=10)
    args = parser.parse_args(argv)
    try:
        result = evaluate(
            load_jsonl(args.queries),
            load_jsonl(args.corpus),
            load_jsonl(args.qrels),
            load_run(args.run),
            args.k,
        )
    except (OSError, EvaluationError) as exc:
        print(f"evaluation failed: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(result, ensure_ascii=False, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
