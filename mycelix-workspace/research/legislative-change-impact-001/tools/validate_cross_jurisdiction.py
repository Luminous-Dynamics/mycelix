#!/usr/bin/env python3
"""Fail-closed structural validator for the LCI cross-jurisdiction CSV corpus."""
from __future__ import annotations
import csv
import sys
from collections import Counter
from pathlib import Path
from typing import Iterable

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "fixtures" / "lci-cross-jurisdiction-v0.1.csv"
HEADER = [
    "case_id", "jurisdiction_scope", "family", "scenario",
    "expected_disposition", "critical_assertion", "forbidden_promotion",
]
ALLOWED_SCOPE = {"ZA", "NA", "CROSS"}
ALLOWED_DISPOSITION = {
    "TRACE_COMPLETE", "REVIEW_REQUIRED", "INDETERMINATE", "REJECTED",
    "FORECAST_ONLY", "OBSERVED_NOT_CAUSAL", "REQUALIFICATION_REQUIRED",
}
FORBIDDEN_TERMS = {"APPLIES", "COMPLIANT", "ENFORCEABLE", "CERTIFIED", "CAUSAL_EFFECT"}

class CorpusError(ValueError):
    pass

def validate_rows(rows: Iterable[dict[str, str]]) -> Counter:
    seen: set[str] = set()
    counts: Counter = Counter()
    scopes: Counter = Counter()
    total = 0
    for line, row in enumerate(rows, start=2):
        total += 1
        if set(row) != set(HEADER):
            raise CorpusError(f"line {line}: header/field mismatch")
        case_id = row["case_id"]
        if not case_id.startswith("LCIX-") or case_id in seen:
            raise CorpusError(f"line {line}: invalid or duplicate case_id {case_id!r}")
        seen.add(case_id)
        if row["jurisdiction_scope"] not in ALLOWED_SCOPE:
            raise CorpusError(f"line {line}: unsupported jurisdiction_scope")
        if row["expected_disposition"] not in ALLOWED_DISPOSITION:
            raise CorpusError(f"line {line}: unsupported disposition")
        for field in ("family", "scenario", "critical_assertion", "forbidden_promotion"):
            if not row[field].strip():
                raise CorpusError(f"line {line}: {field} must be non-empty")
        if row["expected_disposition"] in FORBIDDEN_TERMS:
            raise CorpusError(f"line {line}: legal/causal promotion is forbidden")
        counts[row["expected_disposition"]] += 1
        scopes[row["jurisdiction_scope"]] += 1
    if total != 24:
        raise CorpusError(f"expected 24 cases, found {total}")
    if scopes != Counter({"ZA": 12, "NA": 8, "CROSS": 4}):
        raise CorpusError(f"unexpected scope distribution: {dict(scopes)}")
    return counts

def load_and_validate(path: Path = FIXTURE) -> Counter:
    with path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames != HEADER:
            raise CorpusError("unexpected CSV header")
        return validate_rows(reader)

def main() -> int:
    try:
        counts = load_and_validate()
    except (OSError, csv.Error, CorpusError) as exc:
        print(f"LCI_CROSS_JURISDICTION_REJECT: {exc}", file=sys.stderr)
        return 1
    print(
        "LCI_CROSS_JURISDICTION_PASS cases=24 "
        f"dispositions={dict(sorted(counts.items()))} "
        "scopes=ZA:12,NA:8,CROSS:4"
    )
    print("NONCLAIMS: legal applicability, compliance, causal effect, observed improvement")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
