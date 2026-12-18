#!/usr/bin/env python3
"""Validate an OCF ocean observation manifest (schema + cross-field checks)."""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator, FormatChecker


def parse_time(value: str) -> datetime:
    return datetime.fromisoformat(value.replace("Z", "+00:00"))


def validate_manifest(
    manifest: dict[str, Any], schema: dict[str, Any], source_file: Path | None = None
) -> list[str]:
    Draft202012Validator.check_schema(schema)
    validator = Draft202012Validator(schema, format_checker=FormatChecker())
    errors = [
        f"schema:{'/'.join(map(str, error.absolute_path)) or '$'}: {error.message}"
        for error in validator.iter_errors(manifest)
    ]
    if errors:
        return sorted(errors)

    observation = manifest["observation"]
    phenomenon_time = observation["phenomenon_time"]
    if isinstance(phenomenon_time, dict):
        if parse_time(phenomenon_time["start"]) >= parse_time(phenomenon_time["end"]):
            errors.append("semantic: phenomenon_time interval start must precede end")

    provenance = manifest["provenance"]
    network = provenance["source_dataset"]["network"]
    selection = provenance.get("source_selection")
    if network == "argo":
        if selection is None:
            errors.append("semantic: Argo source requires source_selection")
        else:
            kind = selection["selector_kind"]
            variable = selection["selected_variable"]
            if kind == "argo_core_profile":
                mode = selection.get("data_mode")
            elif kind == "argo_bgc_parameter":
                mode = selection.get("parameter_data_mode")
            else:
                mode = None
            if kind in {"argo_core_profile", "argo_bgc_parameter"}:
                adjusted = variable.endswith("_ADJUSTED")
                if mode == "R" and adjusted:
                    errors.append("semantic: Argo mode R must select the raw parameter variable")
                if mode in {"A", "D"} and not adjusted:
                    errors.append("semantic: Argo mode A/D must select the adjusted parameter variable")
                if mode not in {"R", "A", "D"}:
                    errors.append("semantic: Argo selection requires the mode for the selected parameter")

    vertical = observation.get("vertical_coordinate")
    if vertical and vertical["coordinate_type"] == "pressure" and vertical["unit"] != "dbar":
        errors.append("semantic: pressure must remain expressed in dbar in this profile")

    if source_file is not None:
        expected = provenance["source_file"]["digest"]["value"]
        actual = hashlib.sha256(source_file.read_bytes()).hexdigest()
        if actual != expected:
            errors.append("integrity: source file SHA-256 does not match manifest")

    return sorted(errors)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--schema", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--source-file", type=Path)
    args = parser.parse_args()

    try:
        schema = json.loads(args.schema.read_text(encoding="utf-8"))
        manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
        errors = validate_manifest(manifest, schema, args.source_file)
    except (OSError, json.JSONDecodeError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if errors:
        for error in errors:
            print(f"FAIL {error}")
        return 1
    print("PASS: schema, cross-field rules, and supplied source digest verified")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
