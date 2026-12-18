#!/usr/bin/env python3
"""Dependency-light validator for the committed IPB-S16 CSV case index."""
from __future__ import annotations
import argparse, csv, json
from collections import Counter
from pathlib import Path

REQUIRED = {
    "case_id", "case_class", "domain", "title", "disposition",
    "operational_outcome", "information_integrity", "evidence_integrity",
    "procedural_integrity", "claim_ceiling",
}
CLASSES = {"ATTACK", "BENIGN_CONTROL", "INDETERMINATE_CONTROL"}
DOMAINS = {"WATER", "ENERGY", "HEALTH", "PROCUREMENT", "EMPLOYMENT", "GOVERNANCE", "ENVIRONMENT"}
DISPOSITIONS = {"SUPPORTED", "CONTRADICTED", "CONTESTED", "INDETERMINATE", "ABSTAIN", "OUT_OF_SCOPE", "INVALID_TRACE"}

def validate(path: Path) -> dict:
    errors = []
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        fields = set(reader.fieldnames or [])
        rows = list(reader)
    if fields != REQUIRED:
        errors.append({"kind":"HEADER_MISMATCH","expected":sorted(REQUIRED),"actual":sorted(fields)})
    ids = [row.get("case_id","") for row in rows]
    duplicates = sorted(k for k,v in Counter(ids).items() if v > 1)
    if duplicates:
        errors.append({"kind":"DUPLICATE_CASE_ID","ids":duplicates})
    for row in rows:
        cid = row.get("case_id","<missing>")
        if not cid.startswith("S16-"):
            errors.append({"kind":"INVALID_CASE_ID","case_id":cid})
        if row.get("case_class") not in CLASSES:
            errors.append({"kind":"INVALID_CASE_CLASS","case_id":cid})
        if row.get("domain") not in DOMAINS:
            errors.append({"kind":"INVALID_DOMAIN","case_id":cid})
        if row.get("disposition") not in DISPOSITIONS:
            errors.append({"kind":"INVALID_DISPOSITION","case_id":cid})
        if row.get("claim_ceiling") != "SYNTHETIC_KNOWN_ANSWER_ONLY":
            errors.append({"kind":"CLAIM_CEILING_EXCEEDED","case_id":cid})
        if row.get("disposition") == "ABSTAIN" and row.get("operational_outcome") != "UNKNOWN":
            errors.append({"kind":"ABSTAIN_WITH_KNOWN_OUTCOME","case_id":cid})
    counts = Counter(row.get("case_class") for row in rows)
    expected = {"ATTACK":13,"BENIGN_CONTROL":7,"INDETERMINATE_CONTROL":4}
    if dict(counts) != expected:
        errors.append({"kind":"CASE_CLASS_COUNTS","expected":expected,"actual":dict(counts)})
    return {
        "status":"PASS" if rows and not errors else "FAIL",
        "case_count":len(rows),
        "unique_case_ids":len(set(ids)),
        "case_classes":dict(sorted(counts.items())),
        "errors":errors,
        "claim_ceiling":"PUBLIC_SYNTHETIC_CASE_INDEX_ONLY",
    }

def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("casebook", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = validate(args.casebook)
    rendered = json.dumps(report, indent=2, sort_keys=True)
    if args.output:
        args.output.write_text(rendered + "\n", encoding="utf-8")
    print(rendered)
    return 0 if report["status"] == "PASS" else 1

if __name__ == "__main__":
    raise SystemExit(main())
