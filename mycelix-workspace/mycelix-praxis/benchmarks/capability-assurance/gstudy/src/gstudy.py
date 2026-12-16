#!/usr/bin/env python3
"""Praxis synthetic-first Generalizability Theory G-study / D-study.

Only supports a balanced, fully crossed random-effects candidate x task x
assessor design. This is a design-analysis reference, never a candidate grader,
cut-score setter, credential issuer, or proof of assessment validity.
"""
from __future__ import annotations
import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

MODEL_ID = "praxis-gstudy-p-t-r-mom-v1"

@dataclass(frozen=True)
class Observation:
    candidate: str
    task: str
    assessor: str
    score: float

@dataclass(frozen=True)
class VarianceComponents:
    candidate: float
    task: float
    assessor: float
    candidate_task: float
    candidate_assessor: float
    task_assessor: float
    candidate_task_assessor: float

@dataclass(frozen=True)
class DStudyCell:
    task_count: int
    assessor_count: int
    relative_error_variance: float
    absolute_error_variance: float
    generalizability_coefficient: float | None
    dependability_coefficient: float | None
    absolute_sem: float | None
    coefficient_interpretable: bool

def mean(values: Iterable[float]) -> float:
    xs = list(values)
    if not xs:
        raise ValueError("mean of empty values")
    return sum(xs) / len(xs)

def validate_design(rows: list[Observation]):
    if not rows:
        raise ValueError("at least one observation is required")
    candidates = sorted({x.candidate for x in rows})
    tasks = sorted({x.task for x in rows})
    assessors = sorted({x.assessor for x in rows})
    if min(len(candidates), len(tasks), len(assessors)) < 2:
        raise ValueError("design requires at least two candidates, tasks and assessors")
    seen = set()
    for x in rows:
        key = (x.candidate, x.task, x.assessor)
        if key in seen:
            raise ValueError(f"duplicate candidate/task/assessor cell: {key}")
        seen.add(key)
    expected = len(candidates) * len(tasks) * len(assessors)
    if len(rows) != expected:
        raise ValueError(f"design is not fully crossed: expected {expected} cells, found {len(rows)}")
    return candidates, tasks, assessors

def read_csv(path: Path) -> list[Observation]:
    expected = {"candidate_id", "task_id", "assessor_id", "score"}
    rows = []
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if set(reader.fieldnames or []) != expected:
            raise ValueError(f"CSV columns must be exactly {sorted(expected)}")
        for line, row in enumerate(reader, start=2):
            ids = [(row.get(k) or "").strip() for k in ("candidate_id", "task_id", "assessor_id")]
            if not all(ids):
                raise ValueError(f"line {line}: IDs must be non-empty")
            try:
                score = float(row["score"])
            except (TypeError, ValueError) as exc:
                raise ValueError(f"line {line}: score must be numeric") from exc
            if not math.isfinite(score) or not 0 <= score <= 100:
                raise ValueError(f"line {line}: score must be finite and in [0,100]")
            rows.append(Observation(*ids, score))
    validate_design(rows)
    return rows

def estimate_components(rows: list[Observation]) -> VarianceComponents:
    candidates, tasks, assessors = validate_design(rows)
    p, t, r = len(candidates), len(tasks), len(assessors)
    y = {(x.candidate, x.task, x.assessor): x.score for x in rows}
    grand = mean(y.values())
    pm = {i: mean(y[i,j,k] for j in tasks for k in assessors) for i in candidates}
    tm = {j: mean(y[i,j,k] for i in candidates for k in assessors) for j in tasks}
    rm = {k: mean(y[i,j,k] for i in candidates for j in tasks) for k in assessors}
    ptm = {(i,j): mean(y[i,j,k] for k in assessors) for i in candidates for j in tasks}
    prm = {(i,k): mean(y[i,j,k] for j in tasks) for i in candidates for k in assessors}
    trm = {(j,k): mean(y[i,j,k] for i in candidates) for j in tasks for k in assessors}
    ss_p = t*r*sum((pm[i]-grand)**2 for i in candidates)
    ss_t = p*r*sum((tm[j]-grand)**2 for j in tasks)
    ss_r = p*t*sum((rm[k]-grand)**2 for k in assessors)
    ss_pt = r*sum((ptm[i,j]-pm[i]-tm[j]+grand)**2 for i in candidates for j in tasks)
    ss_pr = t*sum((prm[i,k]-pm[i]-rm[k]+grand)**2 for i in candidates for k in assessors)
    ss_tr = p*sum((trm[j,k]-tm[j]-rm[k]+grand)**2 for j in tasks for k in assessors)
    ss_ptr = sum((y[i,j,k]-ptm[i,j]-prm[i,k]-trm[j,k]+pm[i]+tm[j]+rm[k]-grand)**2
                 for i in candidates for j in tasks for k in assessors)
    dfs = {
        "p": p-1, "t": t-1, "r": r-1,
        "pt": (p-1)*(t-1), "pr": (p-1)*(r-1),
        "tr": (t-1)*(r-1), "ptr": (p-1)*(t-1)*(r-1)
    }
    ss = {"p":ss_p,"t":ss_t,"r":ss_r,"pt":ss_pt,"pr":ss_pr,"tr":ss_tr,"ptr":ss_ptr}
    ms = {k:ss[k]/dfs[k] for k in dfs}
    # Expected-mean-square estimators for fully crossed, balanced p x t x r.
    # Preserve negative estimates; never truncate them to zero.
    return VarianceComponents(
        candidate=(ms["p"]-ms["pt"]-ms["pr"]+ms["ptr"])/(t*r),
        task=(ms["t"]-ms["pt"]-ms["tr"]+ms["ptr"])/(p*r),
        assessor=(ms["r"]-ms["pr"]-ms["tr"]+ms["ptr"])/(p*t),
        candidate_task=(ms["pt"]-ms["ptr"])/r,
        candidate_assessor=(ms["pr"]-ms["ptr"])/t,
        task_assessor=(ms["tr"]-ms["ptr"])/p,
        candidate_task_assessor=ms["ptr"]
    )

def d_study(components: VarianceComponents, tasks: int, assessors: int) -> DStudyCell:
    if tasks < 1 or assessors < 1:
        raise ValueError("D-study task and assessor counts must be positive")
    relative = (components.candidate_task/tasks
                + components.candidate_assessor/assessors
                + components.candidate_task_assessor/(tasks*assessors))
    absolute = (relative + components.task/tasks + components.assessor/assessors
                + components.task_assessor/(tasks*assessors))
    nonnegative = all(v >= 0 for v in asdict(components).values())
    dg = components.candidate + relative
    dp = components.candidate + absolute
    valid = nonnegative and components.candidate > 0 and relative >= 0 and absolute >= 0 and dg > 0 and dp > 0
    return DStudyCell(tasks, assessors, relative, absolute,
                      components.candidate/dg if valid else None,
                      components.candidate/dp if valid else None,
                      math.sqrt(absolute) if valid else None, valid)

def analyze(rows: list[Observation], tasks: list[int], assessors: list[int]) -> dict:
    candidates, task_ids, assessor_ids = validate_design(rows)
    vc = estimate_components(rows)
    grid = [d_study(vc, nt, nr) for nt in sorted(set(tasks)) for nr in sorted(set(assessors))]
    negatives = [k for k,v in asdict(vc).items() if v < 0]
    return {
        "model": MODEL_ID,
        "design": {"candidate_count":len(candidates), "task_count":len(task_ids),
                   "assessor_count":len(assessor_ids), "observation_count":len(rows),
                   "balanced_fully_crossed":True, "score_scale":[0,100]},
        "variance_components":asdict(vc),
        "negative_variance_component_estimates":negatives,
        "d_study":[asdict(x) for x in grid],
        "interpretation":{"status":"design_analysis_only","credential_or_competency_decision":False,
          "cut_score_setting":False,
          "claim_limit":"Conditional on a balanced fully-crossed random-facets p x t x r model and continuous-score treatment. Does not establish construct validity, fairness, transfer, job relevance or predictive validity. Negative component estimates are preserved; coefficients are withheld if any component is negative."}
    }

def parse_counts(value: str, label: str) -> list[int]:
    try:
        out = [int(x.strip()) for x in value.split(",") if x.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{label} must be comma-separated positive integers") from exc
    if not out or any(x < 1 for x in out):
        raise argparse.ArgumentTypeError(f"{label} must contain positive integers")
    return out

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--tasks", default="2,3,4,6")
    parser.add_argument("--assessors", default="1,2,3,4")
    args = parser.parse_args()
    try:
        result = analyze(read_csv(args.input), parse_counts(args.tasks,"--tasks"), parse_counts(args.assessors,"--assessors"))
        data = json.dumps(result, indent=2, sort_keys=True) + "\n"
        if args.output:
            args.output.write_text(data, encoding="utf-8")
        else:
            print(data, end="")
        return 0
    except (OSError, ValueError) as exc:
        parser.exit(2, f"ERROR: {exc}\n")

if __name__ == "__main__":
    raise SystemExit(main())
