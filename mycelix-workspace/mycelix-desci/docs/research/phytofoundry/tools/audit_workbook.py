#!/usr/bin/env python3
"""Non-destructive XLSX inventory. Does not infer biological N or validate assays."""
from __future__ import annotations
import argparse, csv, hashlib, json, re, sys
from datetime import datetime, timezone
from pathlib import Path
try:
    from openpyxl import load_workbook
except ImportError:
    load_workbook = None

CANDIDATE_HEADER = re.compile(
    r"(sample|specimen|accession|tree|morphotype|replicate|injection|batch|qc|blank|standard|compound|feature|peak|mass|retention|rt|mz|fruit|species|tissue|extract)",
    re.I,
)

def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()

def safe(value):
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if hasattr(value, "isoformat"):
        return value.isoformat()
    return str(value)

def audit_workbook(path: Path, preview_rows: int = 0) -> dict:
    if load_workbook is None:
        raise RuntimeError("Install requirements-research.txt (openpyxl required)")
    if not path.is_file():
        raise FileNotFoundError(path)
    if path.suffix.lower() not in {".xlsx", ".xlsm"}:
        raise ValueError("Only .xlsx and .xlsm workbooks are supported")
    if not 0 <= preview_rows <= 100:
        raise ValueError("preview_rows must be between 0 and 100")
    workbook = load_workbook(
        path, read_only=False, data_only=False, keep_vba=path.suffix.lower() == ".xlsm"
    )
    sheets = []
    try:
        for ws in workbook.worksheets:
            headers, preview = {}, []
            nonempty = formula_count = data_rows = 0
            for row_no, row in enumerate(ws.iter_rows(values_only=False), start=1):
                values = [cell.value for cell in row]
                filled = [i for i, value in enumerate(values, start=1) if value is not None]
                if filled:
                    data_rows += 1
                    nonempty += len(filled)
                for cell in row:
                    if isinstance(cell.value, str) and cell.value.startswith("="):
                        formula_count += 1
                if row_no <= 20:
                    for col_no, value in enumerate(values, start=1):
                        if isinstance(value, str) and CANDIDATE_HEADER.search(value):
                            headers.setdefault(value.strip(), []).append(f"r{row_no}c{col_no}")
                if preview_rows and len(preview) < preview_rows and any(v is not None for v in values):
                    preview.append([safe(v) for v in values])
            sheets.append({
                "sheet_name": ws.title, "sheet_state": ws.sheet_state,
                "max_row": ws.max_row, "max_column": ws.max_column,
                "reported_dimension": ws.calculate_dimension(),
                "nonempty_cell_count": nonempty, "rows_with_any_value": data_rows,
                "formula_cell_count": formula_count,
                "merged_range_count": len(ws.merged_cells.ranges),
                "hidden_row_count": sum(1 for row in ws.row_dimensions.values() if row.hidden),
                "hidden_column_count": sum(1 for col in ws.column_dimensions.values() if col.hidden),
                "candidate_header_cells": headers, "preview_rows": preview,
            })
    finally:
        workbook.close()
    return {
        "audit_schema": "phytofoundry-xlsx-audit-0.1",
        "audit_timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "file_name": path.name, "file_size_bytes": path.stat().st_size,
        "sha256": sha256_file(path), "workbook_type": path.suffix.lower(),
        "worksheet_count": len(sheets), "worksheets": sheets,
        "formula_policy": "Formula text is counted; cached results are not recalculated.",
        "interpretation_boundary": (
            "Structural inventory only. Candidate headers are clues, not biological-unit "
            "determinations. Row counts are not biological replicate counts."
        ),
    }

def write_outputs(report: dict, output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "workbook_audit.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    fields = [
        "sheet_name", "sheet_state", "max_row", "max_column", "reported_dimension",
        "nonempty_cell_count", "rows_with_any_value", "formula_cell_count",
        "merged_range_count", "hidden_row_count", "hidden_column_count", "candidate_header_cells",
    ]
    with (output_dir / "sheet_inventory.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for sheet in report["worksheets"]:
            row = {key: sheet.get(key) for key in fields}
            row["candidate_header_cells"] = json.dumps(row["candidate_header_cells"], sort_keys=True)
            writer.writerow(row)

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--preview-rows", type=int, default=0)
    args = parser.parse_args()
    try:
        report = audit_workbook(args.input, args.preview_rows)
        write_outputs(report, args.output_dir)
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2
    print(f"PASS: inventoried {report['worksheet_count']} sheets; SHA-256={report['sha256']}")
    print("NOTE: this is not a biological-replication or assay-validity assessment")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
