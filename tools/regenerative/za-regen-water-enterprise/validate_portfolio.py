#!/usr/bin/env python3
"""Validate the synthetic regional portfolio stress corpus."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ALLOWED = {"BLOCKED", "INDETERMINATE", "NOT_ESTIMABLE"}


def validate_portfolio(data: dict) -> list[str]:
    errors = []
    scenarios = data.get("scenarios")
    if data.get("evidence_scope") != "synthetic_only":
        errors.append("portfolio must be synthetic_only")
    if data.get("score_policy") != "no_aggregate_scalar_score":
        errors.append("portfolio must prohibit aggregate scalar scoring")
    if not isinstance(scenarios, list) or not scenarios:
        return errors + ["scenarios must be a non-empty array"]
    if data.get("scenario_count") != len(scenarios):
        errors.append("scenario_count does not match scenarios length")
    ids = [item.get("scenario_id") for item in scenarios]
    if len(ids) != len(set(ids)):
        errors.append("scenario IDs must be unique")
    for item in scenarios:
        prefix = item.get("scenario_id", "<unknown>")
        if item.get("expected_disposition") not in ALLOWED:
            errors.append(f"{prefix}: unsupported expected disposition")
        if not item.get("hard_guardrails"):
            errors.append(f"{prefix}: hard_guardrails required")
        if not item.get("expected_outcome_vector"):
            errors.append(f"{prefix}: expected_outcome_vector required")
        if not item.get("evidence_to_change_disposition"):
            errors.append(f"{prefix}: evidence_to_change_disposition required")
        if "aggregate_score" in item or "weighted_score" in item:
            errors.append(f"{prefix}: aggregate score is forbidden")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    args = parser.parse_args()
    try:
        data = json.loads(args.input.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"INPUT_ERROR: {exc}", file=sys.stderr)
        return 2
    errors = validate_portfolio(data)
    if errors:
        print("FAIL")
        for error in errors:
            print(f"- {error}")
        return 1
    print("PASS_SYNTHETIC_PORTFOLIO_CONTRACT")
    print(f"scenarios={len(data['scenarios'])}")
    print(f"dispositions={','.join(sorted({x['expected_disposition'] for x in data['scenarios']}))}")
    print("score_policy=no_aggregate_scalar_score")
    print("claim_ceiling=SYNTHETIC_PORTFOLIO_ORACLE_ONLY")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
