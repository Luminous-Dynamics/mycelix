#!/usr/bin/env python3
"""Fail-closed CSV contract checks for the PhytoFoundry research profile.
Research ingestion aid only; not a canonical Mycelix-DeSci validator.
Uses only the Python standard library.
"""
from __future__ import annotations
import argparse
import csv
import sys
from pathlib import Path

REQUIRED_COLUMNS = {
    "DATASET_REGISTER.csv": {"dataset_id", "study_or_dataset", "organism_or_scope", "public_identifier", "license_or_access", "biological_unit_status", "permitted_current_use", "blocking_question", "status"},
    "SOURCE_REGISTER.csv": {"source_id", "year", "title_or_resource", "source_type", "doi_or_url", "license_or_status", "programme_use", "known_limit"},
    "WORK_PACKAGES.csv": {"wp_id", "priority", "work_package", "deliverable", "mode", "dependency", "exit_criteria", "status"},
}
FORBIDDEN_IDENTITY_PROMOTION = {"same tree", "same individual", "verified individual", "confirmed clone"}

def read_csv(path: Path):
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"{path}: missing header")
        rows = list(reader)
        for line, row in enumerate(rows, start=2):
            if None in row:
                raise ValueError(f"{path}:{line}: extra field")
            if any(value is None for value in row.values()):
                raise ValueError(f"{path}:{line}: missing field")
        return list(reader.fieldnames), rows

def validate(path: Path) -> list[str]:
    errors = []
    headers, rows = read_csv(path)
    required = REQUIRED_COLUMNS.get(path.name)
    if required:
        missing = sorted(required - set(headers))
        if missing:
            errors.append(f"missing required columns: {missing}")
    if not rows:
        errors.append("no data rows")
    if path.name == "DATASET_REGISTER.csv":
        seen = set()
        for line, row in enumerate(rows, start=2):
            key = row.get("dataset_id", "").strip()
            if not key or key in seen:
                errors.append(f"row {line}: blank or duplicate dataset_id {key!r}")
            seen.add(key)
            status = row.get("biological_unit_status", "").lower()
            use = row.get("permitted_current_use", "").lower()
            if "unresolved" in status and any(term in use for term in FORBIDDEN_IDENTITY_PROMOTION):
                errors.append(f"row {line}: unresolved biological unit promoted as identity-verified")
            if "not ingested" in row.get("status", "").lower() and any(term in use for term in ("raw-data model training", "individual genotype prediction", "confirmed replicated effect")):
                errors.append(f"row {line}: un-ingested data claim unsupported use")
    if path.name == "WORK_PACKAGES.csv":
        seen = set()
        for line, row in enumerate(rows, start=2):
            key = row.get("wp_id", "").strip()
            if not key or key in seen:
                errors.append(f"row {line}: blank or duplicate wp_id {key!r}")
            seen.add(key)
    return errors

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path)
    path = parser.parse_args().csv_path
    try:
        errors = validate(path)
    except (OSError, UnicodeError, csv.Error, ValueError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        return 1
    print(f"PASS: {path} ({path.stat().st_size} bytes)")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
