#!/usr/bin/env python3
"""Summarize paired baseline-vs-assisted workflow evaluation records.

Standard-library only. This is descriptive support for matched workflow studies,
not a causal-inference engine and not a substitute for a pre-registered design.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import random
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

NUMERIC_FIELDS = (
    "prep_hours",
    "independent_review_minutes",
    "required_evidence_missing",
    "invalid_promotions",
    "rework_events",
)
BOOLEAN_FIELDS = ("service_floor_breach", "rights_or_safety_stop")
REQUIRED_FIELDS = {"pair_id", "case_id", "arm", "sequence_position", "evaluator_id", *NUMERIC_FIELDS, *BOOLEAN_FIELDS}


class EvaluationError(ValueError):
    pass


def _finite_nonnegative(value: str, field: str, row_number: int) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise EvaluationError(f"row {row_number}: {field} must be numeric") from exc
    if not math.isfinite(number) or number < 0:
        raise EvaluationError(f"row {row_number}: {field} must be finite and non-negative")
    return number


def _parse_bool(value: str, field: str, row_number: int) -> bool:
    normalized = value.strip().lower()
    if normalized in {"true", "1", "yes"}:
        return True
    if normalized in {"false", "0", "no"}:
        return False
    raise EvaluationError(f"row {row_number}: {field} must be true/false")


def load_records(path: Path) -> list[dict[str, Any]]:
    try:
        with path.open("r", encoding="utf-8", newline="") as handle:
            reader = csv.DictReader(handle)
            if reader.fieldnames is None:
                raise EvaluationError("CSV has no header")
            missing = REQUIRED_FIELDS - set(reader.fieldnames)
            if missing:
                raise EvaluationError(f"CSV missing columns: {', '.join(sorted(missing))}")
            records: list[dict[str, Any]] = []
            for row_number, row in enumerate(reader, start=2):
                record: dict[str, Any] = dict(row)
                for field in NUMERIC_FIELDS:
                    record[field] = _finite_nonnegative(row[field], field, row_number)
                for field in BOOLEAN_FIELDS:
                    record[field] = _parse_bool(row[field], field, row_number)
                try:
                    record["sequence_position"] = int(row["sequence_position"])
                except (TypeError, ValueError) as exc:
                    raise EvaluationError(f"row {row_number}: sequence_position must be integer 1 or 2") from exc
                record["pair_id"] = row["pair_id"].strip()
                record["case_id"] = row["case_id"].strip()
                record["arm"] = row["arm"].strip().lower()
                record["evaluator_id"] = row["evaluator_id"].strip()
                if not record["pair_id"] or not record["case_id"] or not record["evaluator_id"]:
                    raise EvaluationError(f"row {row_number}: pair_id, case_id and evaluator_id are required")
                if record["arm"] not in {"baseline", "assisted"}:
                    raise EvaluationError(f"row {row_number}: arm must be baseline or assisted")
                if record["sequence_position"] not in {1, 2}:
                    raise EvaluationError(f"row {row_number}: sequence_position must be 1 or 2")
                records.append(record)
    except OSError as exc:
        raise EvaluationError(f"cannot read {path}: {exc}") from exc
    return records


def validate_pairs(records: list[dict[str, Any]]) -> list[tuple[dict[str, Any], dict[str, Any]]]:
    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for row_number, row in enumerate(records, start=1):
        for field in NUMERIC_FIELDS:
            value = row.get(field)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise EvaluationError(f"record {row_number}: {field} must be finite and non-negative")
        for field in BOOLEAN_FIELDS:
            if not isinstance(row.get(field), bool):
                raise EvaluationError(f"record {row_number}: {field} must be boolean")
        grouped[row["pair_id"]].append(row)

    if not grouped:
        raise EvaluationError("no evaluation records")

    pairs = []
    for pair_id, rows in sorted(grouped.items()):
        if len(rows) != 2:
            raise EvaluationError(f"{pair_id}: expected exactly two rows, got {len(rows)}")
        arms = [row["arm"] for row in rows]
        if sorted(arms) != ["assisted", "baseline"]:
            raise EvaluationError(f"{pair_id}: needs exactly one baseline and one assisted row")
        baseline = next(row for row in rows if row["arm"] == "baseline")
        assisted = next(row for row in rows if row["arm"] == "assisted")
        if baseline["case_id"] != assisted["case_id"]:
            raise EvaluationError(f"{pair_id}: case_id differs across arms")
        if baseline["evaluator_id"] == assisted["evaluator_id"]:
            raise EvaluationError(f"{pair_id}: evaluators must differ to avoid direct crossover")
        if {baseline["sequence_position"], assisted["sequence_position"]} != {1, 2}:
            raise EvaluationError(f"{pair_id}: sequence positions must be one each of 1 and 2")
        pairs.append((baseline, assisted))
    return pairs


def _percentile(sorted_values: list[float], q: float) -> float:
    if not sorted_values:
        raise EvaluationError("cannot calculate percentile of empty data")
    position = (len(sorted_values) - 1) * q
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return sorted_values[lower]
    weight = position - lower
    return sorted_values[lower] * (1.0 - weight) + sorted_values[upper] * weight


def _bootstrap_mean_ci(values: list[float], replicates: int, seed: int) -> dict[str, float]:
    if replicates < 100:
        raise EvaluationError("bootstrap_replicates must be at least 100")
    rng = random.Random(seed)
    size = len(values)
    means = []
    for _ in range(replicates):
        means.append(sum(rng.choice(values) for _ in range(size)) / size)
    means.sort()
    return {"lower_95": _percentile(means, 0.025), "upper_95": _percentile(means, 0.975)}


def evaluate_records(records: list[dict[str, Any]], bootstrap_replicates: int = 5000, seed: int = 20261220) -> dict[str, Any]:
    pairs = validate_pairs(records)
    metrics = ("prep_hours", "independent_review_minutes", "required_evidence_missing", "invalid_promotions", "rework_events")
    means: dict[str, dict[str, float]] = {}
    paired_differences: dict[str, list[float]] = {}
    for metric in metrics:
        baseline_values = [base[metric] for base, _ in pairs]
        assisted_values = [assisted[metric] for _, assisted in pairs]
        diffs = [base[metric] - assisted[metric] for base, assisted in pairs]
        paired_differences[metric] = diffs
        ordered_diffs = sorted(diffs)
        middle = len(ordered_diffs) // 2
        median_difference = (
            ordered_diffs[middle]
            if len(ordered_diffs) % 2
            else (ordered_diffs[middle - 1] + ordered_diffs[middle]) / 2.0
        )
        means[metric] = {
            "baseline_mean": sum(baseline_values) / len(baseline_values),
            "assisted_mean": sum(assisted_values) / len(assisted_values),
            "mean_paired_reduction": sum(diffs) / len(diffs),
            "median_paired_reduction": median_difference,
        }
        means[metric]["bootstrap_95_ci"] = _bootstrap_mean_ci(diffs, bootstrap_replicates, seed + len(metric))

    primary = means["prep_hours"]
    baseline_mean = primary["baseline_mean"]
    reduction_percent = (primary["mean_paired_reduction"] / baseline_mean * 100.0) if baseline_mean > 0 else None

    guardrails = {}
    for metric in BOOLEAN_FIELDS:
        guardrails[metric] = {
            "baseline_breaches": sum(1 for base, _ in pairs if base[metric]),
            "assisted_breaches": sum(1 for _, assisted in pairs if assisted[metric]),
            "any_assisted_breach": any(assisted[metric] for _, assisted in pairs),
        }

    return {
        "protocol_version": "0.1.0",
        "pairs": len(pairs),
        "primary_estimand": "paired reduction in preparation person-hours per frozen case",
        "primary_outcome": {
            **primary,
            "reduction_percent_of_baseline_mean": reduction_percent,
            "bootstrap_seed": seed,
            "bootstrap_replicates": bootstrap_replicates,
        },
        "secondary_metrics": {k: v for k, v in means.items() if k != "prep_hours"},
        "guardrails": guardrails,
        "sample_status": "exploratory_small_sample" if len(pairs) < 30 else "requires_preregistered_design_review",
        "interpretation": "descriptive paired workflow comparison only; pairing and bootstrap do not by themselves identify a field causal effect",
        "claim_ceiling": "SYNTHETIC_OR_MATCHED_WORKFLOW_SUMMARY_ONLY_NO_PROJECT_IMPACT_OR_MARKET_ADDITIONALITY",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="paired CSV with baseline and assisted rows")
    parser.add_argument("--output", type=Path, help="optional JSON output path")
    parser.add_argument("--bootstrap-replicates", type=int, default=5000)
    parser.add_argument("--seed", type=int, default=20261220)
    args = parser.parse_args()
    try:
        result = evaluate_records(load_records(args.input), args.bootstrap_replicates, args.seed)
    except EvaluationError as exc:
        print(f"INPUT_OR_PAIRING_ERROR: {exc}", file=sys.stderr)
        return 2

    serialized = json.dumps(result, indent=2, sort_keys=True)
    if args.output:
        try:
            args.output.write_text(serialized + "\n", encoding="utf-8")
        except OSError as exc:
            print(f"OUTPUT_ERROR: {exc}", file=sys.stderr)
            return 2
    print(serialized)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
